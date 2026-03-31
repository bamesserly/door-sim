"""
PyVista visualization of the door simulation.
"""
import numpy as np
import pyvista as pv
from physics import DoorParams, simulate

DOOR_DEPTH = 0.05  # m, cosmetic thickness


def _hinge_axis(params: DoorParams) -> np.ndarray:
    """Unit vector along hinge axis, tilted phi from vertical (z)."""
    return np.array([np.sin(params.phi), 0.0, np.cos(params.phi)])


def _rotate(points: np.ndarray, axis: np.ndarray, theta: float) -> np.ndarray:
    """Rodrigues rotation of Nx3 points around axis through origin by theta radians."""
    c, s = np.cos(theta), np.sin(theta)
    return points * c + np.cross(axis, points) * s + axis * (points @ axis)[:, None] * (1 - c)


def _door_mesh(params: DoorParams, theta: float) -> pv.PolyData:
    z0 = params.z_offset
    door = pv.Box(bounds=(0, params.w, -DOOR_DEPTH / 2, DOOR_DEPTH / 2, z0, z0 + params.h))
    door.points = _rotate(door.points, np.array([0., 1., 0.]), params.phi)
    door.points = _rotate(door.points, _hinge_axis(params), theta)
    return door


def _hinge_line(params: DoorParams) -> pv.PolyData:
    axis = _hinge_axis(params)
    return pv.Line(np.zeros(3), axis * (params.h + 0.5))


def _door_frame(params: DoorParams) -> pv.PolyData:
    top = params.z_offset + params.h
    d = (params.w + params.frame_gap) * np.array([np.cos(params.theta_frame), np.sin(params.theta_frame), 0.])
    pts = np.array([[0., 0., 0.], [0., 0., top], d + [0., 0., top], d + [0., 0., 0.]])
    return pv.lines_from_points(pts)


def _floor(params: DoorParams) -> pv.PolyData:
    return pv.Plane(center=(params.w / 2, params.w / 2, 0), direction=(0, 0, 1), i_size=4, j_size=4)


def _add_static_actors(plotter: pv.Plotter, params: DoorParams) -> None:
    plotter.add_mesh(_hinge_line(params), color="red", line_width=3)
    plotter.add_mesh(_floor(params), color="lightgray")
    plotter.add_mesh(_door_frame(params), color="saddlebrown", line_width=3)


def show_static(params: DoorParams, theta: float = np.pi / 4) -> None:
    plotter = pv.Plotter()
    plotter.add_mesh(_door_mesh(params, theta), color="tan")
    _add_static_actors(plotter, params)
    plotter.show()


def show_animated(params: DoorParams, theta_array: np.ndarray, interval_ms: int = 16) -> None:
    door_mesh = _door_mesh(params, theta_array[0])
    plotter = pv.Plotter(window_size=[1200, 800])
    plotter.add_mesh(door_mesh, color="tan")
    _add_static_actors(plotter, params)

    plotter.show(interactive_update=True, auto_close=False)

    frame = 0
    while True:
        door_mesh.points = _door_mesh(params, theta_array[frame % len(theta_array)]).points
        plotter.update(stime=interval_ms)
        frame += 1


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--phi", type=float, default=0.05)
    parser.add_argument("--z-offset", type=float, default=0.02)
    args = parser.parse_args()

    params = DoorParams(phi=args.phi, z_offset=args.z_offset)
    _, theta_array = simulate(params, theta0=np.pi / 2)
    show_animated(params, theta_array)
