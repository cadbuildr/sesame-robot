"""Library contract: manifest, eval, interfaces, BOM and DAGs of every configurable."""

import importlib.util
import json
from pathlib import Path

import pytest

from cadbuildr.foundation.dag_utils import show_dag
from cadbuildr.foundation.library import get_manifest
from cadbuildr.foundation.library.evaluate import evaluate
from cadbuildr.foundation.library.registry import discover

from cadbuildr_projects.sesame_robot.cad.assemblies import SesameLeg
from cadbuildr_projects.sesame_robot.cad.leg import SesameFemur, SesameFoot
from cadbuildr_projects.sesame_robot.cad.robot import POSES

ROOT = "cadbuildr_projects.sesame_robot"
CLASSES = {
    "SesameRobot",
    "SesameBody",
    "SesameElectronics",
    "SesameLeg",
    "BodyShell",
    "InternalFrame",
    "BottomCover",
    "FacePlate",
    "SesameFemur",
    "SesameFoot",
    "RobotEyes",
    "Battery",
    "ControllerBoard",
}


@pytest.fixture(scope="module")
def manifest():
    errors = []
    m = get_manifest(ROOT, errors=errors)
    assert errors == []
    return m


def test_manifest_lists_every_configurable(manifest):
    items = {i["cls"]: i for i in manifest["items"]}
    assert set(items) == CLASSES
    toolbar = [
        i.split(":", 1)[1] for s in manifest["toolbar"]["sections"] for i in s["items"]
    ]
    assert sorted(toolbar) == sorted(CLASSES)


def test_pose_is_a_configuration_input(manifest):
    robot = next(i for i in manifest["items"] if i["cls"] == "SesameRobot")
    inputs = {i["name"]: i["widget"] for i in robot["inputs"]}
    assert inputs["pose"]["kind"] == "enum"
    assert inputs["pose"]["options"] == [*POSES, "walk"]
    assert inputs["gait_frame"]["integer"] is True
    assert inputs["grounded"]["kind"] == "bool"
    names = {c["name"] for c in robot["configurations"]}
    assert {"stand", "rest", "walk", "Wave (on the floor)"} <= names


def test_leg_angles_are_degree_inputs(manifest):
    leg = next(i for i in manifest["items"] if i["cls"] == "SesameLeg")
    hip = next(i for i in leg["inputs"] if i["name"] == "hip")["widget"]
    assert (hip["unit"], hip["min"], hip["max"]) == ("deg", -135, 135)
    knee = next(i for i in leg["inputs"] if i["name"] == "knee")["widget"]
    assert (knee["min"], knee["max"]) == (0, 180)


@pytest.mark.parametrize(
    "cls,inputs",
    [
        ("SesameRobot", {"pose": "walk", "gait_frame": 2, "grounded": True}),
        ("SesameLeg", {"hip": 20, "knee": 40, "corner": "rear_right"}),
        ("SesameFemur", {"mirrored": True}),
    ],
)
def test_eval(cls, inputs):
    # Under Bazel the package is not installed (no entry point): register the
    # items from the import root and pass module/cls so evaluate finds them.
    items = {i.cls: i for i in discover(ROOT)}
    item = items[cls]
    result = evaluate(
        {"item": item.id, "module": item.module, "cls": cls, "inputs": inputs}
    )
    assert result["ok"], result.get("error")


def test_robot_dag_carries_the_pose_input():
    from cadbuildr_projects.sesame_robot import SesameRobot

    dag = show_dag(SesameRobot(pose="rest"))
    types = {v: k for k, v in dag["serializableNodes"].items()}
    refs = [
        {k: dag["DAG"][v]["params"]["value"] for k, v in n["deps"].items()}
        for n in dag["DAG"].values()
        if types[n["type"]] == "LibraryRef"
    ]
    robot = next(r for r in refs if r["cls"] == "SesameRobot")
    assert json.loads(robot["inputs"])["pose"] == "rest"


def test_femur_carries_a_horn_at_each_end():
    femur = SesameFemur()
    types = {i.iname: i.spec.type_name for i in femur.interfaces}
    assert types["horn"] == types["knee_horn"] == "HornMount"
    assert len(femur.group("horn_screws")) == 4
    assert femur.interface("horn").spec.style == "single"


def test_foot_carries_the_knee_servo():
    types = {i.iname: i.spec.type_name for i in SesameFoot().interfaces}
    assert types["knee_servo"] == "ServoPocket"


def test_leg_corner_is_validated():
    with pytest.raises(ValueError, match="Unknown leg"):
        SesameLeg(corner="middle")


def test_every_part_builds_a_dag():
    from cadbuildr_projects.sesame_robot.cad import electronics, frame

    for part in (
        frame.BodyShell(),
        frame.InternalFrame(),
        frame.BottomCover(),
        electronics.Battery(),
        electronics.ControllerBoard(),
        frame.FacePlate(),
        electronics.RobotEyes(),
        SesameFemur(mirrored=True),
        SesameFoot(mirrored=True),
        SesameLeg(hip=20, knee=40),
    ):
        assert show_dag(part)["DAG"]


def test_bom_rows():
    from cadbuildr_projects.sesame_robot import SesameRobot

    rows = {r["designation"]: r for r in SesameRobot().bom()}
    qty = {k: r["quantity"] for k, r in rows.items()}
    assert qty["MG90S metal-gear micro servo"] == 8
    assert sum(q for k, q in qty.items() if "servo horn" in k) == 8
    # 16 ear screws + 2 cover screws + 4 head screws; 4 horn screws a leg
    assert qty["Pan head self-tapping screw M2 x 5"] == 22
    assert qty["Pan head self-tapping screw M2.5 x 5"] == 16
    assert qty["Sesame femur"] == qty["Sesame femur (mirrored)"] == 2
    assert qty["Sesame foot"] == qty["Sesame foot (mirrored)"] == 2
    assert rows["Sesame head shell"]["procurement"] == "make"
    assert rows["KCD1 rocker switch"]["procurement"] == "buy"
    assert not any("Eyes" in k for k in rows)  # a graphic, excluded
    no_screws = SesameRobot(screws=False).bom()
    assert not any("screw" in r["designation"] for r in no_screws)


def test_bom_csv_is_up_to_date():
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location("make_bom", root / "bom/make_bom.py")
    make_bom = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(make_bom)
    assert (root / "bom" / "bom.csv").read_text() == make_bom.render()
