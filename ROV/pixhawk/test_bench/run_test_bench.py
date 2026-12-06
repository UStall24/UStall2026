# run_test_bench.py
# Thin Python launcher that executes test_can_bridge.lua via lua55.dll
# Target: Pixhawk 4 / ArduSub 4.7.2+ | Project: UStall ROV 2026

import ctypes
import os
import sys

LUA_DLL_PATH = os.environ.get("LUA_DLL_PATH", r"C:\Program Files\lua-5.5.0_Win64_bin\lua55.dll")
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TEST_SUITE_PATH = os.path.join(SCRIPT_DIR, "test_can_bridge.lua")


def main() -> int:
    if not os.path.exists(LUA_DLL_PATH):
        print(f"ERROR: Lua DLL not found at: {LUA_DLL_PATH}", file=sys.stderr)
        print("Set LUA_DLL_PATH or run directly with: lua ROV/pixhawk/test_bench/test_can_bridge.lua", file=sys.stderr)
        return 1

    dll = ctypes.CDLL(LUA_DLL_PATH)
    dll.luaL_newstate.restype = ctypes.c_void_p
    dll.lua_settop.argtypes = [ctypes.c_void_p, ctypes.c_int]
    dll.lua_pushstring.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    dll.lua_pushboolean.argtypes = [ctypes.c_void_p, ctypes.c_int]
    dll.lua_setglobal.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    dll.lua_getglobal.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    dll.lua_getglobal.restype = ctypes.c_int
    dll.lua_tonumberx.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    dll.lua_tonumberx.restype = ctypes.c_double
    dll.lua_tolstring.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    dll.lua_tolstring.restype = ctypes.c_char_p
    dll.luaL_loadfilex.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p]
    dll.luaL_loadfilex.restype = ctypes.c_int
    dll.lua_pcallk.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p]
    dll.lua_pcallk.restype = ctypes.c_int
    dll.lua_close.argtypes = [ctypes.c_void_p]

    L = dll.luaL_newstate()
    if not L:
        print("ERROR: Failed to allocate Lua state", file=sys.stderr)
        return 1

    try:
        # Lua 5.5 exports luaL_openselectedlibs; older versions export luaL_openlibs
        if hasattr(dll, "luaL_openselectedlibs"):
            dll.luaL_openselectedlibs.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
            dll.luaL_openselectedlibs(L, -1, 0)
        elif hasattr(dll, "luaL_openlibs"):
            dll.luaL_openlibs.argtypes = [ctypes.c_void_p]
            dll.luaL_openlibs(L)
        else:
            dll.luaopen_base.argtypes = [ctypes.c_void_p]
            dll.luaopen_base(L)
            dll.lua_settop(L, 0)
            for mod in ("string", "math", "table", "io", "os", "debug"):
                fn = getattr(dll, f"luaopen_{mod}")
                fn.argtypes = [ctypes.c_void_p]
                fn(L)
                dll.lua_setglobal(L, mod.encode("ascii"))

        # Provide script directory and prevent os.exit() from terminating Python before cleanup
        dir_str = (SCRIPT_DIR.replace("\\", "/") + "/").encode("utf-8")
        dll.lua_pushstring(L, dir_str)
        dll.lua_setglobal(L, b"TEST_SCRIPT_DIR")
        dll.lua_pushboolean(L, 1)
        dll.lua_setglobal(L, b"TEST_NO_OS_EXIT")

        rc = dll.luaL_loadfilex(L, TEST_SUITE_PATH.encode("utf-8"), None)
        if rc != 0:
            err = dll.lua_tolstring(L, -1, None)
            print(f"Lua load error: {err.decode('utf-8', errors='replace') if err else rc}", file=sys.stderr)
            return 1

        rc = dll.lua_pcallk(L, 0, 0, 0, None, None)
        if rc != 0:
            err = dll.lua_tolstring(L, -1, None)
            print(f"Lua runtime error: {err.decode('utf-8', errors='replace') if err else rc}", file=sys.stderr)
            return 1

        dll.lua_getglobal(L, b"TEST_FAILED_COUNT")
        failed = int(dll.lua_tonumberx(L, -1, None))
        return 0 if failed == 0 else 1
    finally:
        dll.lua_close(L)


if __name__ == "__main__":
    sys.exit(main())
