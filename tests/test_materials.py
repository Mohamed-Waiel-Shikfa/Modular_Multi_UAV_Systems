"""What cages and struts are made of: one material, or all of its properties."""
import pytest
import yaml

from modular_uav.config import load
from modular_uav.config.fields import ConfigError
from modular_uav.config.loader import derive
from modular_uav.models.materials import CAGE, MATERIALS, STRUT
from modular_uav.models.module import types
from modular_uav.tasks.scorecard import entry_cfg

OWN_CAGE = ["--cage_material", "custom", "--cage_density", "1010", "--elastic_young", "1.7e9", "--elastic_shear", "6e8",
            "--elastic_damping", "0.03"]
OWN_STRUT = ["--strut_material", "custom", "--strut_density", "2700", "--strut_young", "69e9", "--strut_shear", "26e9"]


def values(cfg, fields):
    return {name: getattr(cfg, name) for name in fields}


def test_the_default_is_a_printed_pla_cage_on_carbon_struts():
    """To the last bit what these settings were before there were materials."""
    cfg = load([])
    assert values(cfg, CAGE) == {"cage_density": 1240.0, "elastic_young": 2.35e9, "elastic_shear": 2.35e9 / (2 * (1 + 0.36)),
                                 "elastic_damping": 0.016}
    assert values(cfg, STRUT) == {"strut_density": 1500.0, "strut_young": 1.31e11, "strut_shear": 5.0e9}


@pytest.mark.parametrize("name", MATERIALS)
def test_a_material_sets_all_its_properties_and_each_has_a_source(name):
    cfg = load(["--cage_material", name, "--strut_material", name])
    material = MATERIALS[name]
    assert values(cfg, CAGE) == {field: material[p].value for field, p in CAGE.items()}
    assert values(cfg, STRUT) == {field: material[p].value for field, p in STRUT.items()}
    assert all(p.value > 0 and len(p.source) > 10 for p in material.values())
    assert material["shear"].value < material["young"].value / 2


def test_a_lighter_or_heavier_material_changes_the_weight():
    grams = {m: 1000 * types(load(["--cage", "box", "--cage_material", m]), [0])[0].cage_mass for m in MATERIALS}
    assert grams["pla"] < grams["petg"] < grams["carbon"] < 1.25 * grams["pla"]


@pytest.mark.parametrize("own, fields", [(OWN_CAGE, CAGE), (OWN_STRUT, STRUT)])
def test_your_own_material_needs_every_property(own, fields, capsys):
    cfg = load(own)
    assert list(values(cfg, fields).values()) == [float(x) for x in own[3::2]]
    for i in range(2, len(own), 2):                                      # leave out one after the other
        with pytest.raises(SystemExit) as e:
            load(own[:i] + own[i + 2:])
        assert str(e.value) == f"config error: {own[0][2:]}: custom also needs {own[i][2:]}"


def test_a_material_and_a_property_of_it_do_not_go_together(tmp_path):
    with pytest.raises(SystemExit) as e:
        load(["--elastic_young", "3e9", "--cage_density", "1240"])
    assert str(e.value) == ("config error: cage_material: pla already sets cage_density and elastic_young. Leave them out, or "
                            "describe your own material with cage_material: custom")
    path = tmp_path / "s.yaml"
    path.write_text(yaml.safe_dump({"strut_material": "petg", "strut_shear": 1e9}))
    with pytest.raises(SystemExit, match="strut_material: petg already sets strut_shear. Leave it out, or"):
        load(["--scenario", str(path)])
    assert load(["--cage_density", "null"]).cage_density == 1240


@pytest.mark.parametrize("argv", [["--cage_material", "carbon"], OWN_CAGE])
def test_a_world_is_made_of_one_material(argv):
    cfg = load(["--scenario", "scenarios/world/zoo.yaml", *argv])
    part = derive(cfg, cfg.include[0])
    assert values(part, CAGE) == values(cfg, CAGE) and part.cage_material == cfg.cage_material


def test_a_resolved_config_can_be_resolved_again():
    """As the scorecard does for each of its entries, which may name another material."""
    cfg = load(["--cage_density", "null"])
    assert values(entry_cfg(cfg, {}), CAGE) == values(cfg, CAGE)
    assert values(entry_cfg(cfg, {"cage_material": "carbon"}), CAGE) == values(load(["--cage_material", "carbon"]), CAGE)
    own = load(OWN_CAGE)
    assert values(entry_cfg(own, {}), CAGE) == values(own, CAGE)
    with pytest.raises(ConfigError, match="cage_material: pla already sets elastic_young"):
        entry_cfg(cfg, {"elastic_young": 3e9})
