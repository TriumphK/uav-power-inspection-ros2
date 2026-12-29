import cv2
import numpy as np
import pytest

from uav_landing.markers import CABINET_FIRST, TAG36H11, cabinet_label, outer_tag, pad_marker, small_tag


def find(image):
    aruco = cv2.aruco
    big = cv2.copyMakeBorder(image, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    if hasattr(aruco, 'ArucoDetector'):
        _, ids, _ = aruco.ArucoDetector(aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11), aruco.DetectorParameters()).detectMarkers(big)
    else:
        _, ids, _ = aruco.detectMarkers(big, aruco.Dictionary_get(aruco.DICT_APRILTAG_36h11), parameters=aruco.DetectorParameters_create())
    return [] if ids is None else ids.ravel().tolist()


@pytest.mark.parametrize('number', [0, 5, 50, 63])
def test_pad(number):
    """中间的小码能用 OpenCV 自带的字典认出来，编号对得上"""
    image = pad_marker(number, 1000)
    assert image.shape == (1000, 1000)
    assert number in find(image[380:620, 380:620])


def test_outer_center_is_free():
    """大码中间 2 x 2 格要空着，小码才放得下"""
    for number in (0, 17, 63):
        assert outer_tag(number).shape == (10, 10)
    assert not np.any(outer_tag(0)[4:6, 4:6] != outer_tag(63)[4:6, 4:6])


def test_cabinet_labels():
    for number in (1, 33, 60):
        assert find(cabinet_label(number, 200)) == [CABINET_FIRST + number]
    assert len(set(TAG36H11)) == len(TAG36H11)
    assert small_tag(0).shape == (10, 10)


def test_bad_number():
    with pytest.raises(ValueError):
        pad_marker(64)
