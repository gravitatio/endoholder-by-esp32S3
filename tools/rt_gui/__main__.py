"""python -m rt_gui 入口：仅调用 rt_gui.main.main()，无副作用。"""
from __future__ import annotations

import sys

from .main import main

if __name__ == "__main__":
    sys.exit(main())
