"""What cages and struts can be made of. `cage_material` and `strut_material` pick one of these materials, or `custom`
with every property given by hand; config/resolve.py fills in the settings.

density kg/m^3, young Pa (stretching and bending), shear Pa (twisting), damping: share of critical, for every vibration
mode of a cage. The struts ring with the cage, so their own damping is not used.
"""
from typing import NamedTuple


class Value(NamedTuple):
    value: float
    source: str


MATERIALS = {
    "pla": dict(
        density=Value(1240.0, "Printed PLA, 1.24 g/cm^3 (Ultimaker data sheet)."),
        young=Value(2.35e9, "Tensile tests on printed bars, 2,346.5 MPa, ISO 527 (Ultimaker data sheet). Solid PLA has about "
                    "3.5 GPa (Chisiu 2021, Table 2)."),
        shear=Value(2.35e9 / (2 * (1 + 0.36)), "From the stiffness and Poisson's ratio 0.36 (Chisiu 2021, Table 2)."),
        damping=Value(0.016, "The largest value measured on printed beams, 0.0163 (Cranfield University, "
                      "doi:10.1177/10775463251387454). Joints add damping, so an assembled cage may have 0.02 to 0.05.")),
    "petg": dict(
        density=Value(1270.0, "Printed PETG, 1.27 g/cm^3 (Ultimaker data sheet)."),
        young=Value(1.94e9, "Tensile tests on printed bars (Ultimaker data sheet). Tyburec 2026 has 1.8 GPa for another brand."),
        shear=Value(1.94e9 / (2 * (1 + 0.4)), "*unverified*: from the stiffness and Poisson's ratio 0.4, which Guessasma 2019 "
                    "assumes for the filament. No measurement found. Between 0.33 and 0.45 it moves by about 5 %."),
        damping=Value(0.005, "Below 0.005, measured on a printed frame (Tyburec 2026). This is the upper end.")),
    "carbon": dict(
        density=Value(1500.0, "Pultruded rod, 1.5 g/cm^3 (TAP Plastics data sheet)."),
        young=Value(1.31e11, "Pultruded rod, bending, 19.0 msi (TAP Plastics data sheet). Goodwinds gives 134 GPa in tension."),
        shear=Value(5.0e9, "All fibres run along the rod, so it twists far more easily than it bends. Measured on such carbon "
                    "in epoxy: 5.1 GPa with ultrasound; computed for 1 Hz: 3.85 GPa (Hine and Gusev 2019)."),
        damping=Value(0.005, "*unverified*: no measurement of a rod or a frame found. The material alone has 0.0001 when "
                      "stretched and 0.0055 when twisted, half the loss factors of Hine and Gusev 2019. Taken near the upper "
                      "end, because joints add damping.")),
}
CUSTOM = "custom"
CHOICES = (*MATERIALS, CUSTOM)
# setting -> property
CAGE = {"cage_density": "density", "elastic_young": "young", "elastic_shear": "shear", "elastic_damping": "damping"}
STRUT = {"strut_density": "density", "strut_young": "young", "strut_shear": "shear"}
OF = {"cage_material": CAGE, "strut_material": STRUT}


def sources(prop):
    """Where the values of one property come from, for the Settings page."""
    return " ".join(f"{name}: {m[prop].value:.3g}. {m[prop].source}" for name, m in MATERIALS.items())
