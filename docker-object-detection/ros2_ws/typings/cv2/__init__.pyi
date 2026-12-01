"""Editor signatures for the OpenCV functions used by the color detector."""

from typing import Final

from numpy import ndarray

COLOR_BGR2HSV: Final[int]
COLOR_GRAY2BGR: Final[int]
CC_STAT_AREA: Final[int]
CC_STAT_LEFT: Final[int]
CC_STAT_TOP: Final[int]
CC_STAT_WIDTH: Final[int]
CC_STAT_HEIGHT: Final[int]
CV_32S: Final[int]
CV_16U: Final[int]

def cvtColor(src: ndarray, code: int, dst: ndarray | None = ..., dstCn: int = ...) -> ndarray: ...
def inRange(
    src: ndarray,
    lowerb: ndarray | tuple[int, ...],
    upperb: ndarray | tuple[int, ...],
    dst: ndarray | None = ...,
) -> ndarray: ...
def bitwise_or(
    src1: ndarray, src2: ndarray, dst: ndarray | None = ..., mask: ndarray | None = ...
) -> ndarray: ...
def connectedComponentsWithStats(
    image: ndarray,
    labels: ndarray | None = ...,
    stats: ndarray | None = ...,
    centroids: ndarray | None = ...,
    connectivity: int = ...,
    ltype: int = ...,
) -> tuple[int, ndarray, ndarray, ndarray]: ...
def circle(
    img: ndarray, center: tuple[int, int], radius: int, color: tuple[int, ...],
    thickness: int = ..., lineType: int = ..., shift: int = ...,
) -> ndarray: ...
def imshow(winname: str, mat: ndarray) -> None: ...
def waitKey(delay: int = ...) -> int: ...
