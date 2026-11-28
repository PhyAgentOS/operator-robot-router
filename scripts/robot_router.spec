# -*- mode: python ; coding: utf-8 -*-
a = Analysis(
    ['robot_router_entry.py'],
    pathex=['../src'],
    binaries=[],
    datas=[],
    hiddenimports=['forge_robot_router'],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name='robot_router',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
)
