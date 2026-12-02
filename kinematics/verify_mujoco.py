#!/usr/bin/env python3
"""Measure the rod/receiver gap at each CAD pin in MuJoCo."""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from export_mujoco import DEFAULT_MJCF
from sync_linkage import DEFAULT_URDF, LEGS, Linkage


PIN_NAMES = tuple(f"{loop}Closure_{leg}" for leg in LEGS for loop in ("Drive", "Knee"))


def pin_sites(model):
    if model.neq != len(PIN_NAMES):
        raise ValueError(f"Expected eight linkage closures, got {model.neq}")
    names = [model.equality(i).name for i in range(model.neq)]
    if set(names) != set(PIN_NAMES) or not np.all(model.eq_active0):
        raise ValueError("Missing or inactive CAD closures")
    for index, name in enumerate(names):
        if model.eq_type[index] != mj.mjtEq.mjEQ_CONNECT:
            raise ValueError(f"{name} must connect the two sides of its pin")
        if (model.site(model.eq_obj1id[index]).name, model.site(model.eq_obj2id[index]).name) != (
            f"{name}_rod", f"{name}_receiver"
        ):
            raise ValueError(f"{name} refers to different pin sites")
    return model.eq_obj1id, model.eq_obj2id


def pin_gaps_mm(data, sites):
    rod, receiver = sites
    return 1000 * np.linalg.norm(data.site_xpos[rod] - data.site_xpos[receiver], axis=1)


def check_kinematics(model):
    linkage = Linkage(DEFAULT_URDF)
    names = [model.actuator(i).name for i in range(model.nu)]
    if set(names) != set(linkage.inputs):
        raise ValueError("MuJoCo actuator names differ from the CAD URDF")
    lower, upper = model.actuator_ctrlrange.T
    for index, name in enumerate(names):
        limits = linkage.joints[name].find("limit").attrib
        np.testing.assert_allclose([lower[index], upper[index]], [float(limits[edge]) for edge in ("lower", "upper")])

    addresses = {name: model.jnt_qposadr[model.joint(name).id] for name in linkage.solve({})}
    rng = np.random.default_rng(123)
    cases = np.vstack((np.zeros(model.nu), lower, upper, rng.uniform(lower, upper, size=(500, model.nu))))
    data = mj.MjData(model)
    sites = pin_sites(model)
    largest_gap = 0.0
    for case in cases:
        for name, angle in linkage.solve(dict(zip(names, case))).items():
            data.qpos[addresses[name]] = angle
        mj.mj_kinematics(model, data)
        largest_gap = max(largest_gap, pin_gaps_mm(data, sites).max())
    return len(cases), largest_gap


def simulate(model, seconds, drop_height=0.0, closed=True):
    data = mj.MjData(model)
    sites = pin_sites(model)
    data.eq_active[:] = closed
    if drop_height:
        root = model.jnt_qposadr[model.joint("base_free").id]
        data.qpos[root + 2] += drop_height
    lower, upper = model.actuator_ctrlrange.T
    speed = np.linspace(0.45, 0.9, model.nu)
    phase = np.linspace(0, 2 * np.pi, model.nu, endpoint=False)
    rear_servo = model.actuator("Joint3_RB").id
    rear_test = np.zeros(model.nu)
    rear_test[rear_servo] = lower[rear_servo]
    maximum = np.zeros(model.neq)
    contact_steps = 0
    for tick in range(round(seconds / model.opt.timestep)):
        elapsed = tick * model.opt.timestep
        if 0.6 <= elapsed < 1.2:
            data.ctrl[:] = rear_test
        elif elapsed >= 1.2:
            move_time = elapsed - 1.2
            wave = (1 + np.sin(2 * np.pi * speed * move_time + phase)) / 2
            blend = min(move_time / 0.5, 1)
            data.ctrl[:] = (1 - blend) * rear_test + blend * (lower + (upper - lower) * wave)
        mj.mj_step(model, data)
        mj.mj_kinematics(model, data)
        maximum = np.maximum(maximum, pin_gaps_mm(data, sites))
        contact_steps += data.ncon > 0
    if np.any(data.warning.number) or not np.all(np.isfinite(maximum)):
        raise ValueError(f"Simulation produced numerical warnings: {data.warning.number}")
    return maximum, contact_steps


def report(label, model, gaps):
    index = int(np.argmax(gaps))
    print(f"{label}: {gaps[index]:.6f} mm at {model.equality(index).name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_MJCF)
    args = parser.parse_args()
    model = mj.MjModel.from_xml_path(str(args.model.resolve()))
    print(f"MuJoCo {mj.__version__}, {model.nu} actuators, {model.neq} closures")
    count, static_gap = check_kinematics(model)
    print(f"{count} CAD poses: {static_gap:.9f} mm max pin gap")

    bench_spec = mj.MjSpec.from_file(str(args.model.resolve()))
    bench_spec.delete(bench_spec.joint("base_free"))
    bench_spec.delete(bench_spec.geom("floor"))
    bench = bench_spec.compile()
    bench_gaps, _ = simulate(bench, seconds=12)
    report("Fixed-base sweep, 12 s", bench, bench_gaps)
    floor_gaps, contacts = simulate(model, seconds=12, drop_height=0.030)
    report("Drop 30 mm above the initial pose and move the servos, 12 s", model, floor_gaps)
    print(f"Floor contact in {contacts} physics steps")
    open_gaps, _ = simulate(bench, seconds=1, closed=False)
    report("Control test with closures disabled, 1 s", bench, open_gaps)

    if static_gap > 0.001 or bench_gaps.max() > 0.10 or floor_gaps.max() > 0.10:
        raise SystemExit("A pin gap exceeded the verification tolerance")
    if contacts == 0 or open_gaps.max() < 5:
        raise SystemExit("The simulation did not exercise the expected contact and closure cases")


if __name__ == "__main__":
    main()
