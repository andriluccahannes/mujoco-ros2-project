# === Libs =============================================================================================================
# Standard Libraries:
from enum import Enum, auto
from dataclasses import dataclass
import math

# ROS 2 Libraries:
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future

# Interfaces:
from mujoco_sim_msgs.srv import MoveGripper
from mujoco_sim_msgs.action import MoveToPose
from object_detection_interfaces.srv import GetObjectDetections
from std_srvs.srv import Trigger


# === Global Values ====================================================================================================
# Fahrhöhen (m)
TRAVEL_Z = 0.30
DROP_Z = 0.20
GRIP_DROP = 0.025

# Timeouts (s)
GRIPPER_TIMEOUT = 5.0
GOAL_ACCEPT_TIMEOUT = 2.0
MOVE_TIMEOUT = 10.0
DETECTION_TIMEOUT = 10.0

# Home Pose des TCP (x, y, z)
HOME_POSE = (-0.134, 0.25, 0.40)

BIN_POSITIONS = {
    "red": (-0.4, 0.45),    # linker Bin
    "blue": (0.4, 0.45),    # rechter Bin
}

BIN_SIZE = (0.28, 0.38)

class GripperCommand(Enum):
    OPEN = 0.085
    CLOSE = 0.0

class State(Enum):
    HOME = auto()
    DETECT = auto()
    SELECT = auto()
    PICK = auto()
    PLACE = auto()
    STOPPED = auto()
    DONE = auto()
    ERROR = auto()

@dataclass
class LEGO:
    color: str
    x: float
    y: float
    z: float
    angle: float = 0.0
    done: bool = False


# === Helper ===========================================================================================================
async def wait_for_future(node: Node, future: Future, timeout_sec: float) -> bool:
    """
    Beschreibung:
     - Wartet non-blocking auf ein Future, höchstens timeout_sec Sekunden
     - Während des Wartens läuft der Executor weiter (Timer, Services, Stop-Befehle, ...)

    Rückgabe:
     - True  = Future ist fertig, Ergebnis über future.result()
     - False = Timeout
    """
    # Hilfs-Future: wird entweder vom Ergebnis oder vom Timeout erfüllt (wer zuerst kommt)
    waiter = Future()

    # Wird aufgerufen, wenn das eigentliche Future fertig ist
    def on_done(_future: Future) -> None:
        if not waiter.done():
            waiter.set_result(True)

    # Wird aufgerufen, wenn der Timer abläuft
    def on_timeout() -> None:
        if not waiter.done():
            waiter.set_result(False)

    # Beide Auslöser registrieren
    future.add_done_callback(on_done)
    timer = node.create_timer(timeout_sec, on_timeout)

    # Hier pausieren, bis einer der beiden Auslöser feuert
    finished = await waiter

    # Timer wieder entfernen
    node.destroy_timer(timer)
    return finished

def check_if_pos_in_area(pos: LEGO, center: tuple[float, float], size: tuple[float, float]) -> bool:
    """
    Prüft, ob pos (x, y) innerhalb eines Rechtecks liegt.
    center = Mittelpunkt (x, y), size = Kantenlängen (x, y)
    """
    # Je Achse: (Wert, Mittelpunkt, Kantenlänge)
    axes = [
        (pos.x, center[0], size[0]),
        (pos.y, center[1], size[1]),
    ]

    for value, mid, length in axes:
        half = length / 2
        lower = mid - half
        upper = mid + half
        # Liegt eine Achse außerhalb, liegt der Punkt außerhalb
        if not (lower < value < upper):
            return False

    # Alle Achsen lagen im Bereich
    return True
        

# === Adapter ==========================================================================================================
class RobotInterface:
    """
    Beschreibung:
     - Kümmert sich um die Kommunikation mit dem Roboter und bietet einheitliche externe Funktionen (Adapter Pattern)
     - Alle Befehle sind async: sie pausieren mit 'await', blockieren aber den Node nicht

    Variablen:
     - gripper_client (Service-Client)
     - arm_client (Action-Client)
     - current_goal (Handle der laufenden Bewegung, None wenn keine läuft)
     - stopped (True = keine neuen Befehle annehmen)

    Interne Funktionen:
     - _build_pose_goal()
     - _cancel_late_goal()

    Externe Funktionen:
     - move_gripper()
     - move_to_pose()
     - has_object()
     - stop()
     - release()
    """

    def __init__(self, node: Node):
        self.node = node
        self._object_grasped = False
        self.current_goal: ClientGoalHandle | None = None
        self.stopped = False

        # Service-Client Objekt (type, name)
        self.gripper_client = self.node.create_client(MoveGripper, "/mj/move_gripper")

        # Action-Client Objekt (Node, type, name)
        self.arm_client = ActionClient(self.node, MoveToPose, "/mj/move_to_pose")

        # Warten, bis Gripper-Service und Arm-Action-Server verfügbar sind
        # (läuft vor dem Spinnen, blockieren ist hier also unkritisch)
        while not (
            self.gripper_client.wait_for_service(timeout_sec=1.0)
            and
            self.arm_client.wait_for_server(timeout_sec=1.0)
        ):
            self.node.get_logger().info("Warte auf Gripper- und Arm-Server ...")

    # Goal-Message aus Koordinaten bauen (intern)
    def _build_pose_goal(self, x: float, y: float, z: float, angle: float) -> MoveToPose.Goal:
        goal = MoveToPose.Goal()
        goal.target_pose.header.frame_id = "world"
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = z

        # Gripper nach unten, um 'angle' um die Vertikale gedreht
        half = angle / 2.0
        goal.target_pose.pose.orientation.x = math.cos(half)
        goal.target_pose.pose.orientation.y = math.sin(half)
        goal.target_pose.pose.orientation.z = 0.0
        goal.target_pose.pose.orientation.w = 0.0
        return goal

    # Goal abbrechen, das erst nach dem Accept-Timeout angenommen wurde (intern)
    def _cancel_late_goal(self, goal_future: Future) -> None:
        goal_handle = goal_future.result()
        if goal_handle is not None and goal_handle.accepted:
            self.node.get_logger().warning("Verspätet angenommenes Goal wird abgebrochen")
            goal_handle.cancel_goal_async()

    # Gripper ansteuern (extern)
    async def move_gripper(self, command: GripperCommand) -> bool:
        # Nach einem Stop keine neuen Befehle ausführen
        if self.stopped:
            self.node.get_logger().warning("Gestoppt: Gripper-Befehl wird ignoriert")
            return False

        # Grasp-Status zurücksetzen
        self._object_grasped = False

        # Zielöffnung aus dem Enum-Wert lesen
        width = command.value

        # Request-Objekt bauen und Wert eintragen
        request = MoveGripper.Request()
        request.width = width

        # Request asynchron senden, gibt ein Future zurück
        future = self.gripper_client.call_async(request)

        # Pausieren, bis die Response da ist (oder Timeout)
        finished = await wait_for_future(self.node, future, GRIPPER_TIMEOUT)

        # Prüfen, ob überhaupt eine Response kam
        if not finished:
            # Offenen Request verwerfen, eine späte Antwort wird ignoriert
            self.gripper_client.remove_pending_request(future)
            self.node.get_logger().error("Keine Antwort vom Gripper-Service")
            return False

        # Response lesen
        response = future.result()

        # Grasp-Status für spätere Abfrage speichern
        self._object_grasped = response.object_grasped
        self.node.get_logger().info(f"success: {response.success}, object_grasped: {response.object_grasped}")
        return response.success

    # Arm ansteuern (extern)
    async def move_to_pose(self, x: float, y: float, z: float, angle: float = 0.0) -> bool:
        # Nach einem Stop keine neuen Befehle ausführen
        if self.stopped:
            self.node.get_logger().warning("Gestoppt: Bewegungsbefehl wird ignoriert")
            return False

        # Pose in MoveToPose.Goal übersetzen
        goal = self._build_pose_goal(x, y, z, angle)

        # Schritt 1: Goal senden und auf Annahme warten
        goal_future = self.arm_client.send_goal_async(goal)
        finished = await wait_for_future(self.node, goal_future, GOAL_ACCEPT_TIMEOUT)

        # Schritt 1: Prüfen, ob der Server überhaupt geantwortet hat
        if not finished:
            # Falls das Goal später doch noch angenommen wird, sofort wieder abbrechen
            goal_future.add_done_callback(self._cancel_late_goal)
            self.node.get_logger().error("Keine Antwort vom Arm-Server")
            return False

        goal_handle = goal_future.result()

        # Schritt 1: Prüfen, ob das Goal angenommen wurde (z. B. unerreichbare Pose -> abgelehnt)
        if not goal_handle.accepted:
            self.node.get_logger().error("Goal abgelehnt")
            return False

        # Schritt 1: Stop kam, während wir auf die Annahme gewartet haben
        if self.stopped:
            goal_handle.cancel_goal_async()
            return False

        # Handle merken, damit stop() die Bewegung abbrechen kann
        self.current_goal = goal_handle

        # Schritt 2: Auf das Ergebnis der Bewegung warten
        result_future = goal_handle.get_result_async()
        finished = await wait_for_future(self.node, result_future, MOVE_TIMEOUT)

        # Bewegung ist vorbei (fertig, abgebrochen oder Timeout)
        self.current_goal = None

        # Schritt 2: Prüfen, ob ein Ergebnis kam
        if not finished:
            # Bewegung wirklich abbrechen, sonst fährt der Arm weiter
            goal_handle.cancel_goal_async()
            self.node.get_logger().error("Kein Ergebnis vom Arm-Server (Timeout), Bewegung abgebrochen")
            return False

        # Schritt 2: Bewegung wurde per Stop abgebrochen
        if self.stopped:
            self.node.get_logger().warning("Bewegung durch Stop abgebrochen")
            return False

        # Schritt 2: response enthält .status und .result
        response = result_future.result()
        result = response.result
        self.node.get_logger().info(f"success: {result.success}, message: {result.message}")
        self.node.get_logger().info(f"position_error: {result.position_error:.4f} m")
        return result.success

    # Objekt gegriffen? (extern)
    def has_object(self) -> bool:
        return self._object_grasped

    # Laufende Bewegung abbrechen und keine neuen Befehle mehr annehmen (extern)
    def stop(self) -> None:
        self.stopped = True

        # Läuft gerade eine Bewegung? Dann Cancel an den Action-Server schicken
        goal_handle = self.current_goal
        if goal_handle is not None:
            goal_handle.cancel_goal_async()

    # Befehle wieder freigeben (extern)
    def release(self) -> None:
        self.stopped = False


class DetectionInterface:
    """
    Beschreibung:
     - Kümmert sich um die Kommunikation mit der Detection Node (Adapter Pattern)

    Variablen:
     - client (Service-Client für /detection/detect_legos)

    Interne Funktionen:
     - _to_lego_list()

    Externe Funktionen:
     - ask_for_lego_positions()
    """

    def __init__(self, node: Node):
        self.node = node

        # Service-Client Objekt (type, name)
        self.client = self.node.create_client(GetObjectDetections, "/od/get_object_detections")
        
        # Warten, bis der Detection-Service verfügbar ist
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info("Warte auf DetectLEGOs-Server ...")

    # LEGO-Positionen abfragen (extern)
    async def ask_for_lego_positions(self) -> list[LEGO] | None:
        # Request bauen und senden
        request = GetObjectDetections.Request()
        future = self.client.call_async(request)

        # Pausieren, bis die Response da ist (oder Timeout)
        finished = await wait_for_future(self.node, future, DETECTION_TIMEOUT)

        # Fehlerfälle prüfen
        if not finished:
            # Offenen Request verwerfen, eine späte Antwort wird ignoriert
            self.client.remove_pending_request(future)
            self.node.get_logger().error("Keine Antwort vom Detection-Service")
            return None

        response = future.result()
        if not response.ready:
            self.node.get_logger().error(f"Detection fehlgeschlagen!")
            return None

        # Übersetzung in dataclass
        lego_list = self._to_lego_list(response)
        return lego_list

    # ROS-Message -> Liste aus LEGO-Objekten (intern)
    def _to_lego_list(self, response: GetObjectDetections.Response) -> list[LEGO]:
        lego_list: list[LEGO] = []
        detections = response.detections

        # Jede Farbe mit ihrer Punktliste verknüpfen
        color_groups = [
            ("red", detections.red_points),
            ("blue", detections.blue_points),
        ]

        # Äußere Schleife: Farbe wechselt automatisch
        for color, points in color_groups:
            # Innere Schleife: alle Punkte dieser Farbe
            for point in points:
                entry = LEGO(
                    color=color,
                    x=point.x,
                    y=point.y,
                    z=point.z,
                )
                lego_list.append(entry)

        return lego_list


# === State Machine ====================================================================================================
class TaskPlanner:
    """
    Beschreibung:
     - Schaltet die verschiedenen Zustände durch (State Pattern)
     - Bietet die Services ~/stop und ~/resume (std_srvs/Trigger) zum Unterbrechen

    Variablen:
     - robot (zum Aufrufen der Befehle an den Roboter)
     - detection (zum Abfragen der LEGO-Positionen)
     - logger
     - lego_list (Speicher für Objekte zum Greifen)
     - current_lego (aktuell bearbeitetes Objekt)
     - state
     - stop_requested (True, sobald ein Stop angefordert wurde)
     - resume_future (wird von ~/resume erfüllt)

    Interne Funktionen:
     - _do_home()
     - _do_detect()
     - _do_select()
     - _do_pick()
     - _do_place()
     - _do_stopped()
     - _do_error()
     - _on_stop()
     - _on_resume()

    Externe Funktionen:
     - run()
    """

    def __init__(self, node: Node, robot: RobotInterface, detection: DetectionInterface):
        self.robot = robot
        self.detection = detection
        self.logger = node.get_logger()
        self.lego_list: list[LEGO] = []
        self.current_lego: LEGO | None = None
        self.state = State.HOME
        self.stop_requested = False
        self.resume_future: Future | None = None

        # Services zum Unterbrechen und Fortsetzen ("~" = unter dem Node-Namen, also /task_planner/stop)
        self.stop_service = node.create_service(Trigger, "~/stop", self._on_stop)
        self.resume_service = node.create_service(Trigger, "~/resume", self._on_resume)

        # Zuordnung Zustand -> Handler-Methode
        self.handlers = {}
        self.handlers[State.HOME] = self._do_home
        self.handlers[State.DETECT] = self._do_detect
        self.handlers[State.SELECT] = self._do_select
        self.handlers[State.PICK] = self._do_pick
        self.handlers[State.PLACE] = self._do_place
        self.handlers[State.STOPPED] = self._do_stopped
        self.handlers[State.ERROR] = self._do_error

    async def run(self) -> None:
        while self.state != State.DONE:
            handler = self.handlers[self.state]
            next_state = await handler()

            # Ein Stop hat Vorrang vor dem regulären Folgezustand
            if self.stop_requested and self.state != State.STOPPED:
                next_state = State.STOPPED

            self.logger.info(f"{self.state.name} -> {next_state.name}")
            self.state = next_state

    async def _do_home(self) -> State:
        # Home Pose holen (Tuple in drei Variablen entpacken)
        x, y, z = HOME_POSE

        # In die Home Pose fahren (Arm aus dem Kamerabild)
        ok = await self.robot.move_to_pose(x, y, z)
        if not ok:
            return State.ERROR
        return State.DETECT

    async def _do_detect(self) -> State:
        # Positionen von der Object Detection abfragen (Arm ist in HOME, also nicht im Bild)
        lego_list = await self.detection.ask_for_lego_positions()

        # None = Detection hat nicht geantwortet oder ist fehlgeschlagen
        if lego_list is None:
            return State.ERROR

        # Liste speichern; jedes Objekt startet mit done = False
        self.lego_list = lego_list

        # LEGOs im richtigen BIN als done markieren
        for obj in self.lego_list:
            # Bin passend zur Objektfarbe holen (None, falls es keinen gibt)
            target_bin = BIN_POSITIONS.get(obj.color)
            if target_bin is None:
                continue
            in_bin = check_if_pos_in_area(obj, target_bin, BIN_SIZE)
            if in_bin:
                obj.done = True

        self.logger.info(f"{len(self.lego_list)} LEGOs erkannt")
        return State.SELECT

    async def _do_select(self) -> State:
        # Erstes noch nicht erledigtes Objekt suchen
        for obj in self.lego_list:
            if not obj.done:
                self.current_lego = obj
                break
        else:
            # Kein break -> alle Objekte erledigt (oder Liste leer)
            self.current_lego = None
            
            # Zum Abschluss in die Home Pose fahren
            x, y, z = HOME_POSE
            await self.robot.move_to_pose(x, y, z)
            
            return State.DONE
        return State.PICK

    async def _do_pick(self) -> State:
        # Position des aktuellen LEGOs holen
        x = self.current_lego.x
        y = self.current_lego.y
        z = self.current_lego.z - GRIP_DROP
        angle = self.current_lego.angle

        # Schritt 1: auf Fahrhöhe über den Greifpunkt fahren
        ok = await self.robot.move_to_pose(x, y, TRAVEL_Z, angle)
        if not ok:
            return State.ERROR

        # Schritt 2: Gripper öffnen
        ok = await self.robot.move_gripper(GripperCommand.OPEN)
        if not ok:
            return State.ERROR

        # Schritt 3: zum Greifpunkt absenken
        ok = await self.robot.move_to_pose(x, y, z, angle)
        if not ok:
            return State.ERROR

        # Schritt 4: Gripper schließen
        ok = await self.robot.move_gripper(GripperCommand.CLOSE)
        if not ok:
            return State.ERROR

        # Schritt 5: prüfen, ob ein Objekt gegriffen wurde
        if not self.robot.has_object():
            return State.ERROR

        # Schritt 6: wieder auf Fahrhöhe anheben
        ok = await self.robot.move_to_pose(x, y, TRAVEL_Z, angle)
        if not ok:
            return State.ERROR

        return State.PLACE

    async def _do_place(self) -> State:
        # Farbe des aktuell gegriffenen Objekts lesen
        color = self.current_lego.color

        # Bin-Position holen (Tuple in zwei Variablen entpacken)
        bin_x, bin_y = BIN_POSITIONS[color]

        # Schritt 1: auf Fahrhöhe über den Bin fahren
        ok = await self.robot.move_to_pose(bin_x, bin_y, TRAVEL_Z)
        if not ok:
            return State.ERROR

        # Schritt 2: auf Ablagehöhe absenken
        ok = await self.robot.move_to_pose(bin_x, bin_y, DROP_Z)
        if not ok:
            return State.ERROR

        # Schritt 3: Gripper öffnen, damit das Objekt in den Bin fällt
        ok = await self.robot.move_gripper(GripperCommand.OPEN)
        if not ok:
            return State.ERROR

        # Schritt 4: wieder hochfahren, damit der Gripper nicht am Rand hängen bleibt
        ok = await self.robot.move_to_pose(bin_x, bin_y, TRAVEL_Z)
        if not ok:
            return State.ERROR

        # Objekt als erledigt markieren
        self.current_lego.done = True

        # Zurück zur Auswahl des nächsten Objekts
        return State.SELECT

        # Home Pose holen (Tuple in drei Variablen entpacken)
        x, y, z = HOME_POSE

        # In die Home Pose fahren (Arm aus dem Kamerabild)
        ok = await self.robot.move_to_pose(x, y, z)
        if not ok:
            return State.ERROR
        return State.DONE

    async def _do_stopped(self) -> State:
        # Pausieren, bis ~/resume aufgerufen wird (Node bleibt währenddessen ansprechbar)
        self.logger.warning("Gestoppt, warte auf ~/resume ...")
        await self.resume_future

        # Stop zurücksetzen und Roboter wieder freigeben
        self.stop_requested = False
        self.resume_future = None
        self.robot.release()

        # Neu starten wie nach einem Fehler: Home anfahren und neu detektieren
        return State.HOME

    async def _do_error(self) -> State:
        return State.HOME

    # Service-Callback für ~/stop
    def _on_stop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self.stop_requested:
            response.success = True
            response.message = "Bereits gestoppt"
            return response

        # Stop merken, Future für das spätere Resume anlegen und Roboter anhalten
        self.stop_requested = True
        self.resume_future = Future()
        self.robot.stop()

        self.logger.warning("Stop angefordert")
        response.success = True
        response.message = "Gestoppt"
        return response

    # Service-Callback für ~/resume
    def _on_resume(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if not self.stop_requested:
            response.success = False
            response.message = "Nicht gestoppt"
            return response

        # Wartenden _do_stopped() aufwecken
        self.resume_future.set_result(True)

        self.logger.info("Resume angefordert")
        response.success = True
        response.message = "Fortgesetzt"
        return response


# === Main =============================================================================================================
def main():
    # ROS 2 initialisieren
    rclpy.init()

    # Node bauen
    node = Node("task_planner")

    # Roboter-Interface bauen
    robot = RobotInterface(node)

    # Detection-Interface bauen
    detection = DetectionInterface(node)

    # Planner bauen
    planner = TaskPlanner(node, robot, detection)

    # Executor anlegen und Node registrieren
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    # run() als Task einplanen (startet, sobald der Executor spinnt)
    task = executor.create_task(planner.run())

    # Spinnen, bis run() fertig ist (State DONE); Callbacks laufen währenddessen weiter
    executor.spin_until_future_complete(task)

    # Eine Exception aus run() hier sichtbar machen (sonst bliebe sie im Task verborgen)
    task.result()

    # Node zerstören und ROS 2 sauber beenden
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
