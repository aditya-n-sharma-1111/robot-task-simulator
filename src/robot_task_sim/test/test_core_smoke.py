"""Quick end-to-end check: every task runs and a report is produced (~30 s)."""
import os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from robotsim import report, runner


def test_example_cell_runs():
    scn = runner.load_scenario(os.path.join(os.path.dirname(__file__), "..", "config", "example_cell.yaml"))
    with tempfile.TemporaryDirectory() as d:
        run = runner.run_scenario(scn, d, trials=0, do_sweeps=False, log=lambda *_: None)
        an = report.analyze(run)
        report.write(run, an, d)
        assert os.path.getsize(os.path.join(d, "report.md")) > 1000
    names = {r["stage"]["name"]: r["nominal"] for r in run["results"]}
    # UR5e: the panel gets cleaned (coverage ok) but the force loop is flagged as too lively
    assert names["pre_clean_panel"]["summary"]["coverage"] >= 0.95
    assert any(w["stage"] == "pre_clean_panel" and "force" in w["title"].lower() for w in an["weak_points"])
    assert names["pre_insert_pins"]["success"]
    assert not names["post_bolt_near_wall"]["success"]      # designed-in access problem must be caught
    assert any(w["stage"] == "post_bolt_near_wall" for w in an["weak_points"])


def test_encrypted_mesh_roundtrip():
    import numpy as np, trimesh
    from robotsim.parts import encrypt_file, load_part
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "p.stl")
        trimesh.creation.box((0.1, 0.1, 0.02)).export(src)
        key = encrypt_file(src, src + ".enc")
        os.environ["ROBOTSIM_PART_KEY"] = key
        p = load_part(dict(source="mesh", path=src + ".enc", encrypted=True, alias="secret", proxy="bbox"))
        assert p.fingerprint != "placeholder" and p._mesh_bytes
