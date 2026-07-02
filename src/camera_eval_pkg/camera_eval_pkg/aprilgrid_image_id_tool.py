#!/usr/bin/env python3

import argparse
import os
from typing import List, Sequence, Tuple

import cv2
import numpy as np


APRILTAG_FAMILIES = {
    'tag16h5': 'DICT_APRILTAG_16h5',
    'tag25h9': 'DICT_APRILTAG_25h9',
    'tag36h10': 'DICT_APRILTAG_36h10',
    'tag36h11': 'DICT_APRILTAG_36h11',
}


def create_dictionary(tag_family):
    family_key = tag_family.lower()
    if family_key not in APRILTAG_FAMILIES:
        supported = ', '.join(sorted(APRILTAG_FAMILIES.keys()))
        raise ValueError(
            f'Unsupported tag_family "{tag_family}". Supported: {supported}'
        )

    cv2_name = APRILTAG_FAMILIES[family_key]
    if not hasattr(cv2.aruco, cv2_name):
        raise RuntimeError(
            f'This OpenCV build does not provide cv2.aruco.{cv2_name}'
        )

    dictionary_id = getattr(cv2.aruco, cv2_name)
    if hasattr(cv2.aruco, 'getPredefinedDictionary'):
        return cv2.aruco.getPredefinedDictionary(dictionary_id)
    return cv2.aruco.Dictionary_get(dictionary_id)


def create_detector_params():
    params = cv2.aruco.DetectorParameters_create()
    if hasattr(cv2.aruco, 'CORNER_REFINE_SUBPIX'):
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if hasattr(params, 'detectInvertedMarker'):
        params.detectInvertedMarker = True
    if hasattr(params, 'adaptiveThreshWinSizeMax'):
        params.adaptiveThreshWinSizeMax = 53
    if hasattr(params, 'adaptiveThreshWinSizeStep'):
        params.adaptiveThreshWinSizeStep = 8
    if hasattr(params, 'minMarkerPerimeterRate'):
        params.minMarkerPerimeterRate = 0.01
    if hasattr(params, 'aprilTagQuadDecimate'):
        params.aprilTagQuadDecimate = 0.0
    if hasattr(params, 'aprilTagMinWhiteBlackDiff'):
        params.aprilTagMinWhiteBlackDiff = 3
    return params


def detect_markers(gray, dictionary, params, try_inverted=True):
    corners, ids, rejected = cv2.aruco.detectMarkers(
        gray,
        dictionary,
        parameters=params
    )
    normal_count = 0 if ids is None else len(ids)

    if normal_count > 0 or not try_inverted:
        return corners, ids, rejected, 'normal'

    inverted = cv2.bitwise_not(gray)
    inv_corners, inv_ids, inv_rejected = cv2.aruco.detectMarkers(
        inverted,
        dictionary,
        parameters=params
    )
    inverted_count = 0 if inv_ids is None else len(inv_ids)
    if inverted_count > normal_count:
        return inv_corners, inv_ids, inv_rejected, 'inverted'
    return corners, ids, rejected, 'normal'


def draw_ids(image, corners, ids):
    cv2.aruco.drawDetectedMarkers(image, corners, ids)
    for tag_corners, tag_id in zip(corners, ids.reshape(-1)):
        pts = tag_corners.reshape(4, 2)
        center = np.mean(pts, axis=0).astype(int)
        cv2.putText(
            image,
            str(int(tag_id)),
            (int(center[0]) + 6, int(center[1]) - 6),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.9,
            (0, 0, 255),
            2,
            cv2.LINE_AA
        )


def marker_centers(corners, ids):
    items = []
    for tag_corners, tag_id in zip(corners, ids.reshape(-1)):
        pts = tag_corners.reshape(4, 2)
        center = np.mean(pts, axis=0)
        items.append({
            'id': int(tag_id),
            'x': float(center[0]),
            'y': float(center[1]),
        })
    return items


def split_rows(items, rows):
    if not items:
        return []

    by_y = sorted(items, key=lambda item: item['y'])
    if rows <= 0:
        rows = 1

    # The board photo is expected to be roughly upright. Splitting by sorted y
    # gives a readable layout even when a few tags are missing.
    if len(by_y) < rows:
        return [[item] for item in by_y]

    row_sizes = [len(by_y) // rows] * rows
    for index in range(len(by_y) % rows):
        row_sizes[index] += 1

    grouped = []
    offset = 0
    for size in row_sizes:
        grouped.append(sorted(by_y[offset:offset + size], key=lambda item: item['x']))
        offset += size
    return grouped


def format_layout(rows, expected_cols):
    if not rows:
        return []

    width = max(
        2,
        max(len(str(item['id'])) for row in rows for item in row)
    )
    lines = []
    for row in rows:
        ids = [str(item['id']).rjust(width) for item in row]
        if expected_cols > 0 and len(row) != expected_cols:
            ids.append(f'  ({len(row)} tags)')
        lines.append(' '.join(ids))
    return lines


def output_path_for(input_path):
    root, ext = os.path.splitext(input_path)
    if not ext:
        ext = '.png'
    return f'{root}_ids{ext}'


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Detect AprilTag IDs in a still AprilGrid image.'
    )
    parser.add_argument('image_path', help='Path to the board image.')
    parser.add_argument(
        '--family',
        default='tag36h11',
        help='AprilTag family, default: tag36h11.'
    )
    parser.add_argument('--rows', type=int, default=6, help='Expected rows.')
    parser.add_argument('--cols', type=int, default=6, help='Expected columns.')
    parser.add_argument(
        '--output',
        default='',
        help='Annotated output image path. Default: <input>_ids.<ext>.'
    )
    parser.add_argument(
        '--no-inverted',
        action='store_true',
        help='Do not retry detection on inverted grayscale image.'
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    image = cv2.imread(args.image_path, cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit(f'Could not read image: {args.image_path}')

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dictionary = create_dictionary(args.family)
    params = create_detector_params()
    corners, ids, rejected, mode = detect_markers(
        gray,
        dictionary,
        params,
        try_inverted=not args.no_inverted
    )

    rejected_count = 0 if rejected is None else len(rejected)
    detected_count = 0 if ids is None else len(ids)
    print(f'image: {args.image_path}')
    print(f'family: {args.family}')
    print(f'detection_mode: {mode}')
    print(f'detected_tags: {detected_count}')
    print(f'rejected_candidates: {rejected_count}')

    if ids is None or detected_count == 0:
        print('No AprilTag IDs detected.')
        return 2

    detected_ids = [int(tag_id) for tag_id in ids.reshape(-1)]
    print('detected_ids:', detected_ids)

    rows = split_rows(marker_centers(corners, ids), args.rows)
    print('')
    print('layout, image top-to-bottom and left-to-right:')
    for line in format_layout(rows, args.cols):
        print(line)

    annotated = image.copy()
    draw_ids(annotated, corners, ids)
    output_path = args.output or output_path_for(args.image_path)
    if cv2.imwrite(output_path, annotated):
        print('')
        print(f'annotated_image: {output_path}')
    else:
        print('')
        print(f'failed_to_save_annotated_image: {output_path}')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
