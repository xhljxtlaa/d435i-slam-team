#!/usr/bin/env python3
"""Capture the local QGC/Gazebo windows as reproducible simulation evidence."""
import argparse
import ctypes
import os
from pathlib import Path
import subprocess
import time

os.environ['QT_QPA_PLATFORM'] = 'xcb'
import cv2
import numpy as np
from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication


def application_windows():
    x11 = ctypes.CDLL('libX11.so.6')
    pointer, number = ctypes.c_void_p, ctypes.c_ulong
    x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    x11.XOpenDisplay.restype = pointer
    x11.XDefaultRootWindow.argtypes = [pointer]
    x11.XDefaultRootWindow.restype = number
    x11.XInternAtom.argtypes = [pointer, ctypes.c_char_p, ctypes.c_int]
    x11.XInternAtom.restype = number
    x11.XGetWindowProperty.argtypes = [pointer, number, number, ctypes.c_long, ctypes.c_long, ctypes.c_int,
                                      number, ctypes.POINTER(number), ctypes.POINTER(ctypes.c_int),
                                      ctypes.POINTER(number), ctypes.POINTER(number), ctypes.POINTER(pointer)]
    x11.XFree.argtypes = [pointer]
    display = x11.XOpenDisplay(None)
    if not display:
        raise RuntimeError('X11 display is unavailable')

    def property_values(window, name):
        kind, count, remaining = number(), number(), number()
        fmt, data = ctypes.c_int(), pointer()
        atom = x11.XInternAtom(display, name.encode(), False)
        x11.XGetWindowProperty(display, window, atom, 0, 1024, False, 0,
                              ctypes.byref(kind), ctypes.byref(fmt), ctypes.byref(count),
                              ctypes.byref(remaining), ctypes.byref(data))
        if not data:
            return []
        values = list(ctypes.cast(data, ctypes.POINTER(number))[:count.value]) if fmt.value == 32 else []
        x11.XFree(data)
        return values

    root = x11.XDefaultRootWindow(display)
    windows = property_values(root, '_NET_CLIENT_LIST')
    if not windows:
        x11.XQueryTree.argtypes = [pointer, number, ctypes.POINTER(number), ctypes.POINTER(number), ctypes.POINTER(ctypes.POINTER(number)), ctypes.POINTER(ctypes.c_uint)]
        returned_root, parent = number(), number()
        children = ctypes.POINTER(number)()
        count = ctypes.c_uint()
        x11.XQueryTree(display, root, ctypes.byref(returned_root), ctypes.byref(parent), ctypes.byref(children), ctypes.byref(count))
        windows = list(children[:count.value])
        if children:
            x11.XFree(children)

    x11.XGetGeometry.argtypes = [pointer, number, ctypes.POINTER(number), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint)]
    def area(window):
        root = number(); x, y = ctypes.c_int(), ctypes.c_int()
        w, h, border, depth = [ctypes.c_uint() for _ in range(4)]
        ok = x11.XGetGeometry(display, window, ctypes.byref(root), ctypes.byref(x), ctypes.byref(y), ctypes.byref(w), ctypes.byref(h), ctypes.byref(border), ctypes.byref(depth))
        return w.value*h.value if ok else 0
    windows.sort(key=area, reverse=True)
    selected = {}
    for name in ['QGroundControl', 'gzclient']:
        result = subprocess.run(['pgrep', '-x', name], capture_output=True, text=True)
        pids = {int(v) for v in result.stdout.split()}
        for window in windows:
            pid = property_values(window, '_NET_WM_PID')
            if pid and pid[0] in pids:
                selected[name] = window
                break
    x11.XMoveResizeWindow.argtypes = [pointer, number, ctypes.c_int, ctypes.c_int, ctypes.c_uint, ctypes.c_uint]
    x11.XFlush.argtypes = [pointer]
    for name, window in selected.items():
        x11.XMoveResizeWindow(display, window, 0 if name == 'QGroundControl' else 950, 0, 950 if name == 'QGroundControl' else 650, 900)
    x11.XFlush(display)
    time.sleep(1)
    return selected


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=12)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    app = QApplication([])
    windows = application_windows()
    if len(windows) != 2:
        raise RuntimeError(f'Expected QGC and Gazebo windows, found {windows}')
    writers = {}
    try:
        until = time.monotonic() + args.seconds
        while time.monotonic() < until:
            began = time.monotonic()
            app.processEvents()
            for name, window in windows.items():
                pixmap = app.primaryScreen().grabWindow(window)
                if pixmap.isNull():
                    continue
                image = pixmap.toImage().convertToFormat(QImage.Format_RGB888)
                pixels = image.bits()
                pixels.setsize(image.sizeInBytes())
                rgb = np.asarray(pixels).reshape(image.height(), image.bytesPerLine())[:, :image.width()*3]
                frame = cv2.cvtColor(rgb.reshape(image.height(), image.width(), 3), cv2.COLOR_RGB2BGR)
                if name not in writers:
                    writer = cv2.VideoWriter(str(args.output / (name + '.avi')), cv2.VideoWriter_fourcc(*'MJPG'),
                                             5, (image.width(), image.height()))
                    if not writer.isOpened():
                        raise RuntimeError('MJPEG video writer unavailable')
                    writers[name] = writer
                writers[name].write(frame)
                pixmap.save(str(args.output / (name + '.png')))
            time.sleep(max(0, .2 - (time.monotonic() - began)))
    finally:
        for writer in writers.values():
            writer.release()
    print('CAPTURED', args.output)


if __name__ == '__main__':
    main()
