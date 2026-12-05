"""Muestra cómo se llena la libreta del navegador en un laberinto 8×8."""

from dataclasses import dataclass

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from matplotlib.widgets import Slider

from eval.grid_navigation import GridNavigator
from sim.maze_env import MazeEnv


@dataclass(frozen=True)
class Foto:
    casillas: tuple
    pasillos: tuple
    robot: tuple


def grabar_recorrido():
    """Guarda lo que el navegador recuerda después de cada movimiento."""
    entorno = MazeEnv(level=5, split="val")
    navegador = GridNavigator.for_environment(entorno, 5)
    try:
        _, info = entorno.reset(options={"maze_seed": 10073})
        navegador.reset(info["odom_pose"], info["distance_to_goal"], info["angle_to_goal"])
        robot = tuple(info["pose"][:2] / entorno.cell_size)
        fotos = [Foto((), (), robot)]

        while True:
            # El navegador decide usando las distancias y su estimación de posición.
            orden = navegador.act(entorno.latest_scan, entorno.odom_pose)
            _, _, terminado, tiempo_agotado, info = entorno.step(orden)

            # Cada entrada de graph guarda una casilla y los pasos abiertos que detectó.
            pasillos = {
                tuple(sorted((casilla, vecina)))
                for casilla, salidas in navegador.graph.items()
                for vecina in salidas
            }
            robot = tuple(info["pose"][:2] / entorno.cell_size)
            fotos.append(Foto(tuple(navegador.graph), tuple(sorted(pasillos)), robot))
            if terminado or tiempo_agotado:
                break

        return fotos, navegador.goal, navegador.size, info["success"]
    finally:
        entorno.close()


def dibujar_libreta(fotos, meta, tamano, llego):
    figura, mapa = plt.subplots(figsize=(6.5, 7))
    figura.subplots_adjust(top=0.88, bottom=0.19)
    control = figura.add_axes([0.2, 0.065, 0.64, 0.04])
    barra = Slider(control, "Paso", 0, len(fotos) - 1, valinit=0, valstep=1, valfmt="%d")

    color_casilla = "#dcecff"
    color_pasillo = "#2563a8"
    color_robot = "#142a43"
    color_meta = "#bf392a"
    leyenda = [
        Patch(color=color_casilla, label="Casilla revisada"),
        Line2D([], [], color=color_pasillo, linewidth=3, label="Paso abierto"),
        Line2D([], [], color=color_robot, marker="o", linestyle="none", label="Robot"),
        Line2D([], [], color=color_meta, marker="*", linestyle="none", label="Meta"),
    ]
    figura.legend(handles=leyenda, loc="upper center", ncols=2, frameon=False)

    def actualizar(paso):
        paso = int(paso)
        foto = fotos[paso]
        mapa.clear()
        mapa.set(xlim=(0, tamano), ylim=(0, tamano), aspect="equal")
        mapa.set_xticks(range(tamano + 1), labels=[])
        mapa.set_yticks(range(tamano + 1), labels=[])
        mapa.tick_params(length=0)
        mapa.grid(color="#b6c0cb", linewidth=0.55)
        mapa.set_axisbelow(True)
        for x, y in foto.casillas:
            mapa.add_patch(Rectangle((x, y), 1, 1, color=color_casilla, zorder=0))
        for (x1, y1), (x2, y2) in foto.pasillos:
            mapa.plot(
                [x1 + 0.5, x2 + 0.5], [y1 + 0.5, y2 + 0.5],
                color=color_pasillo, linewidth=3,
            )
        mapa.scatter(meta[0] + 0.5, meta[1] + 0.5, marker="*", s=190, color=color_meta, zorder=4)
        mapa.scatter(*foto.robot, s=55, color=color_robot, edgecolors="white", zorder=5)
        estado = " · Llegó a la meta" if llego and paso == len(fotos) - 1 else ""
        mapa.set_title(f"{len(foto.casillas)} casillas revisadas{estado}")
        figura.canvas.draw_idle()

    barra.on_changed(actualizar)
    actualizar(0)
    return figura, barra


if __name__ == "__main__":
    figura, barra = dibujar_libreta(*grabar_recorrido())
    plt.show()
