"""Gallery cards: which card (layout), row (variant) and section (group) a run belongs to, and the one-line blurb."""
import pytest

from modular_uav.viz import gallery


@pytest.mark.parametrize("scenario, folder, phases, want", [
    ("scenarios/box/3x3/base.yaml", "box_3x3_base", [], ("box", "box/3x3", "base")),
    ("scenarios/box/3x3/fail.yaml", "x", [], ("box", "box/3x3", "fail")),
    ("/abs/repo/scenarios/tiling/kagome/circle.yaml", "x", [], ("tiling", "tiling/kagome", "circle")),
    ("scenarios/box/3x3.yaml", "box_3x3_fail", [], ("box", "box/3x3", "fail")),                       # new flat file: folder suffix
    ("scenarios/tetra/4.yaml", "tetra_4_circle_pybullet_full", [], ("tetra", "tetra/4", "circle")),
    ("scenarios/hex/7.yaml", "run1", [{"phase": "HOVER"}, {"phase": "FAILURE"}], ("hex", "hex/7", "fail")),
    ("scenarios/hex/7.yaml", "run1", [{"phase": "CIRCLE"}], ("hex", "hex/7", "circle")),
    ("scenarios/hex/7.yaml", "run1", [{"phase": "HOVER"}], ("hex", "hex/7", "base")),
    ("scenarios/hover/box.yaml", "hover_box", [], ("hover", "hover/box", "base")),
    ("scenarios/world/zoo.yaml", "world_zoo", [{"phase": "CIRCLE"}], ("world", "world/zoo", "base")),
    ("scenarios/realism/imu_static.yaml", "imu_static-mujoco", [], ("realism", "realism/imu_static", "base")),
    ("scenarios/showcase/box3x3-elastic.yaml", "x", [{"phase": "HOVER"}], ("showcase", "showcase/box3x3-elastic", "base")),
    ("/abs/scenarios/showcase/box3x3-decentralised.yaml", "x", [{"phase": "FAILURE"}], ("showcase", "showcase/box3x3-decentralised", "fail")),
    ("scenarios/studies/positioning-off.yaml", "x", [], ("other", "studies/positioning-off", "base")),
    (None, "x", [], ("other", "other", "base")),
])
def test_layout_of(scenario, folder, phases, want):
    assert gallery.layout_of(scenario, folder, phases) == want


def test_header_sentence(tmp_path):
    f = tmp_path / "a.yaml"
    f.write_text("# box/3x3: Nine modules in a 3 x 3 square (Garanger et al. 2026, Fig. 13a),\n#   docked face to face. More.\n#\n# Mission: x\nk: 1\n")
    assert gallery.header_sentence(f) == "Nine modules in a 3 x 3 square (Garanger et al. 2026, Fig. 13a), docked face to face."
    assert gallery.header_sentence(tmp_path / "missing.yaml") == ""


def test_blurb_reads_flat_or_nested_scenario(tmp_path, monkeypatch):
    (tmp_path / "scenarios/box/3x3").mkdir(parents=True)
    (tmp_path / "scenarios/box/3x3/base.yaml").write_text("# box/3x3/base: Old layout sentence.\n")
    (tmp_path / "scenarios/box/pair.yaml").write_text("# box/pair: New layout sentence.\n")
    monkeypatch.setattr(gallery, "ROOT", tmp_path)
    assert (gallery.blurb("box/3x3"), gallery.blurb("box/pair"), gallery.blurb("box/none")) == (
        "Old layout sentence.", "New layout sentence.", "")


def test_showcase_structure():
    """SHOWCASE is plain data the client reads: unique keys, valid variants, every layout path resolvable and titled."""
    assert len({s["key"] for s in gallery.SHOWCASE}) == len(gallery.SHOWCASE)
    for sec in gallery.SHOWCASE:
        assert sec["title"] and sec["about"] and sec["entries"]
        for e in sec["entries"]:
            assert set(e) <= {"layout", "variants", "sub", "note"}
            assert set(e.get("variants", gallery.VARIANTS)) <= set(gallery.VARIANTS)
            assert (gallery.ROOT / f"scenarios/{e['layout']}.yaml").is_file() or e["layout"].startswith("showcase/")
            if e["layout"].startswith("showcase/"):
                assert e["layout"] in gallery.TITLES
    for realism in ("ideal", "full"):                                  # the library, once per preset chapter
        shown = [e["layout"] for s in gallery.SHOWCASE if s["key"] == f"variety-{realism}" for e in s["entries"]]
        assert "box/3x3" in shown and "world/zoo" in shown and len(shown) == len(set(shown)) == 27
    chapters = [s["chapter"] for s in gallery.SHOWCASE if s.get("chapter")]
    assert [c.split(" ")[0] for c in chapters] == ["1", "2", "3", "4"] and gallery.SHOWCASE[0]["key"] == "upstream"
    assert all(s.get("realism") in ("ideal", "full") for s in gallery.SHOWCASE)


def test_showcase_run_gets_card_keys(tmp_path):
    from tests.test_realism_viz import fake_run
    fake_run(tmp_path / "r", "scenarios/showcase/box3x3-elastic.yaml")
    (e,), _ = gallery.index([tmp_path])
    assert (e["group"], e["layout"], e["variant"], e["card"]) == ("showcase", "showcase/box3x3-elastic", "base", "Elastic cage")
