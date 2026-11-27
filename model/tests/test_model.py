"""Mass-model integrity checks independent of kinematics/sizing routines."""
import json

import mujoco
import numpy as np
import pytest

from arm4.model import (ARMATURE, JOINT_NAMES, LENGTHS, assert_report_matches_generated,
                        assert_xml_matches_generated, combine, components, load_model, mass_report)


@pytest.mark.parametrize("material", ["pla", "petg", "aluminium"])
def test_full_inertias_and_mjcf_mass_agree(material):
    from arm4.model import Design
    model = load_model(material=material)
    for name, parts in components(Design(material=material)).items():
        p = combine(parts)
        inertia = np.asarray(p["inertia_kg_m2"])
        eigenvalues = np.linalg.eigvalsh(inertia)
        assert np.min(eigenvalues) > 0
        assert np.max(eigenvalues) <= np.sum(eigenvalues)-np.max(eigenvalues)+1e-15
        body_id = model.body(name).id
        assert model.body_mass[body_id] == pytest.approx(sum(part.mass_kg for part in parts), abs=1e-14)
        np.testing.assert_allclose(model.body_ipos[body_id], p["com_m"], atol=1e-15)
        np.testing.assert_allclose(model.body_inertia[body_id], np.diag(inertia), atol=1e-15)
    assert model.nq == model.nv == model.nu == 4
    assert tuple(model.joint(i).name for i in range(4)) == JOINT_NAMES
    np.testing.assert_allclose(model.dof_armature, ARMATURE, atol=1e-16)
    assert sum(LENGTHS) == pytest.approx(.430)


def test_zero_payload_is_exact_and_payload_not_counted_twice():
    empty, loaded = load_model(), load_model(1.0)
    payload_id = empty.body("payload").id
    assert empty.body_mass[payload_id] == 0
    assert loaded.body_mass[payload_id] == 1
    assert sum(loaded.body_mass)-sum(empty.body_mass) == pytest.approx(1.0)
    np.testing.assert_array_equal(loaded.body_inertia[payload_id], np.zeros(3))
    data = mujoco.MjData(loaded)
    mujoco.mj_forward(loaded, data)
    assert np.isfinite(data.qacc).all()


def test_checked_in_xml_matches_generator():
    from arm4.model import ROOT
    assert_xml_matches_generated((ROOT/"arm4.xml").read_text())
    checked_in = mujoco.MjModel.from_xml_path(str(ROOT/"arm4.xml"))
    generated = load_model()
    for name in ("body_mass", "body_ipos", "body_inertia", "body_pos", "jnt_axis",
                 "jnt_range", "dof_armature", "actuator_gear"):
        np.testing.assert_allclose(getattr(checked_in, name), getattr(generated, name),
                                   rtol=1e-14, atol=1e-15, err_msg=name)
    reports = json.loads((ROOT/"mass_properties.json").read_text())
    for material in ("pla", "petg", "aluminium"):
        assert_report_matches_generated(reports[material], mass_report(material))


@pytest.mark.parametrize("payload", [-1, float("nan"), float("inf")])
def test_invalid_payload_rejected(payload):
    with pytest.raises(ValueError):
        load_model(payload)


def test_armature_adds_expected_mass_matrix_diagonal():
    base, geared = load_model(armature_scale=0), load_model()
    matrices = []
    for model in (base, geared):
        data = mujoco.MjData(model)
        data.qpos[:] = [.5, .4, -.7, .3]
        mujoco.mj_forward(model, data)
        matrix = np.zeros((4, 4))
        # MuJoCo 3.x takes the packed qM array; 4.x takes MjData.
        if int(mujoco.__version__.split(".")[0]) >= 4:
            mujoco.mj_fullM(model, data, matrix)
        else:
            mujoco.mj_fullM(model, matrix, data.qM)
        matrices.append(matrix)
    np.testing.assert_allclose(matrices[1]-matrices[0], np.eye(4)*ARMATURE, atol=1e-15)
