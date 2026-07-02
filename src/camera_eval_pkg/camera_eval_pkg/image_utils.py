import cv2
import numpy as np


def cv_image_to_gray(cv_image, encoding):
    if cv_image.ndim == 2:
        return cv_image

    if cv_image.ndim != 3:
        raise ValueError(f'Unsupported image shape: {cv_image.shape}')

    encoding = encoding.lower()

    if cv_image.shape[2] == 1:
        return cv_image[:, :, 0]

    if cv_image.shape[2] == 2:
        if 'uyvy' in encoding:
            return cv_image[:, :, 1]
        return cv_image[:, :, 0]

    if encoding == 'rgb8':
        return cv2.cvtColor(cv_image, cv2.COLOR_RGB2GRAY)
    if encoding == 'bgr8':
        return cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
    if encoding == 'rgba8':
        return cv2.cvtColor(cv_image, cv2.COLOR_RGBA2GRAY)
    if encoding == 'bgra8':
        return cv2.cvtColor(cv_image, cv2.COLOR_BGRA2GRAY)

    return cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)


def cv_image_to_display_bgr(cv_image, encoding, gray=None):
    encoding = encoding.lower()

    if cv_image.ndim == 2:
        return gray_to_display_bgr(cv_image)

    if cv_image.ndim != 3:
        raise ValueError(f'Unsupported image shape: {cv_image.shape}')

    channels = cv_image.shape[2]
    if channels == 1:
        return gray_to_display_bgr(cv_image[:, :, 0])
    if channels == 2:
        bgr = yuv422_to_bgr(cv_image, encoding)
        if bgr is not None:
            return bgr
        if gray is None:
            gray = cv_image_to_gray(cv_image, encoding)
        return gray_to_display_bgr(gray)

    if encoding == 'rgb8':
        return cv2.cvtColor(cv_image, cv2.COLOR_RGB2BGR)
    if encoding == 'bgr8':
        return cv_image.copy()
    if encoding == 'rgba8':
        return cv2.cvtColor(cv_image, cv2.COLOR_RGBA2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(cv_image, cv2.COLOR_BGRA2BGR)

    return cv_image[:, :, :3].copy()


def yuv422_to_bgr(cv_image, encoding):
    if cv_image.dtype != np.uint8:
        return None

    normalized = (
        encoding.lower()
        .replace('-', '')
        .replace('_', '')
        .replace(' ', '')
    )

    if 'uyvy' in normalized or 'y422' in normalized:
        code = cv2.COLOR_YUV2BGR_UYVY
    elif 'yvyu' in normalized:
        code = cv2.COLOR_YUV2BGR_YVYU
    elif (
        'yuyv' in normalized
        or 'yuy2' in normalized
        or 'yuv422' in normalized
    ):
        code = cv2.COLOR_YUV2BGR_YUY2
    else:
        return None

    try:
        return cv2.cvtColor(np.ascontiguousarray(cv_image), code)
    except cv2.error:
        return None


def gray_to_display_bgr(gray):
    gray_u8 = gray_to_display_u8(gray)
    return cv2.cvtColor(gray_u8, cv2.COLOR_GRAY2BGR)


def gray_to_display_u8(gray):
    gray_array = np.asarray(gray)
    if gray_array.dtype == np.uint8:
        return gray_array

    gray_float = gray_array.astype(np.float32)
    if gray_float.size and np.nanmax(gray_float) > 255.0:
        gray_float = gray_float * (255.0 / 65535.0)

    return np.clip(gray_float, 0.0, 255.0).astype(np.uint8)
