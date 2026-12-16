# PyInstaller build of RoverSim: two programs in one folder.
#   RoverSim.exe      the GUI (no console window)
#   roversim-cli.exe  the command-line simulator (file or stdin)
# Build with: scripts/build_exe.sh

from PyInstaller.utils.hooks import collect_all

# Data files, copied under the same paths resources.resource_path() uses.
datas = [
    ("images", "images"),
    ("src/assets", "src/assets"),
]
# MuJoCo ships native libraries and plugins that PyInstaller does not find on its own.
mj_datas, mj_binaries, mj_hidden = collect_all("mujoco")
# MuJoCo's renderer imports glfw (and its glfw3.dll) only at the first render,
# so PyInstaller's import scan misses it; without it the 3D view crashes the app.
glfw_datas, glfw_binaries, glfw_hidden = collect_all("glfw")


def analysis(script):
    return Analysis(
        [script],
        pathex=["src"],
        datas=datas + mj_datas + glfw_datas,
        binaries=mj_binaries + glfw_binaries,
        hiddenimports=mj_hidden + glfw_hidden + ["glfw"],
    )


gui = analysis("src/main.py")
cli = analysis("src/cli.py")


def exe(a, name, console):
    return EXE(
        PYZ(a.pure),
        a.scripts,
        exclude_binaries=True,
        name=name,
        console=console,
        icon="images/RoverSim_icon.jpeg",
    )


coll = COLLECT(
    exe(gui, "RoverSim", console=False), gui.binaries, gui.datas,
    exe(cli, "roversim-cli", console=True), cli.binaries, cli.datas,
    name="RoverSim",
)
