"""Linux stand-in for the Windows-only msvcrt.getch used by the LeRobot plugins."""
import os
import sys


def getch():
    """Block until one byte arrives on standard input and return it."""
    return os.read(sys.stdin.fileno(), 1)
