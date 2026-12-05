"""JetMax on MuJoCo. The default Linux renderer uses offscreen EGL."""

import os
import sys

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")


def __getattr__(name):
    # Defer engine loading so recordings can be read without an OpenGL context.
    if name == "JetMaxEnv":
        from .env import JetMaxEnv

        return JetMaxEnv
    raise AttributeError(name)


__all__ = ["JetMaxEnv"]
