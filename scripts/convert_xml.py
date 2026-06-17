#!/usr/bin/env python3
"""URDF to MuJoCo XML converter with --model support."""

import argparse
import os

import mujoco


MODEL_REGISTRY = {
    "evt2": {
        "urdf": "resources/evt2/urdf/evt2_mujoco.urdf",
        "out": "resources/evt2/urdf/evt2.xml",
    },
    "tienkung2_lite": {
        "urdf": "resources/tienkung2_lite/urdf/tienkung2_lite_mujoco.urdf",
        "out": "resources/tienkung2_lite/urdf/tienkung2_lite.xml",
    },
    "tiangong2_pro": {
        "urdf": "resources/tiangong2_pro/urdf/tiangong2pro_mujoco.urdf",
        "out": "resources/tiangong2_pro/urdf/tiangong2pro.xml",
    },
    "tg3": {
        "urdf": "resources/tiangong3/urdf/tiangong3_mujoco.urdf",
        "out": "resources/tiangong3/urdf/tiangong3.xml",
    },
}


def convert(model_name: str) -> None:
    if model_name not in MODEL_REGISTRY:
        raise ValueError(
            f"Unknown model '{model_name}'. Choose from: {list(MODEL_REGISTRY.keys())}"
        )
    spec = MODEL_REGISTRY[model_name]
    model = mujoco.MjModel.from_xml_path(spec["urdf"])
    mujoco.mj_saveLastXML(spec["out"], model)
    print(f"Converted {spec['urdf']} → {spec['out']}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert URDF to MuJoCo XML")
    parser.add_argument(
        "--model",
        "-m",
        type=str,
        default="evt2",
        choices=list(MODEL_REGISTRY.keys()),
        help="Model to convert (default: evt2)",
    )
    args = parser.parse_args()
    convert(args.model)


if __name__ == "__main__":
    main()
