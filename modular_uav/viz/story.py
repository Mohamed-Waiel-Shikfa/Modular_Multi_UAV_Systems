"""The research story of the pages: a chosen list of flights, told in order, to be read from top to bottom.

Edit it here; nothing about it is in the JavaScript. A flight is one of those that come with the simulator, by its name in viz/chosen.py, so the
words are about that very recording, whatever else was flown on this computer. After it was flown anew, check what its text says about it.

In a text,

    [words](12.5)   point at a moment of the flight: the page lights it and opens the replay there
    [^kiran]        is a footnote: SOURCES has its text, and the page lists them at its end

`show` is what the replay opens with, so that it shows what the text is about: views and measurements by their names in the
address (docs/results.md), and the speed. Without it, the usual ones.

An entry with `flights` is told once for all of them: below each other, each with its own few words, or with `beside`, two
flights next to each other that also open next to each other. `heading` is what stands over each of those two.
"""
import re

from modular_uav.viz import chosen

SOURCES = dict(
    zhou="The model of S. Zhou, as shipped with gym-pybullet-drones: J. Panerati et al., Learning to fly: a Gym environment with PyBullet physics "
         "for reinforcement learning of multi-agent quadcopter control, IROS 2021.",
    kiran="A. Kiran, N. Ayanian and K. Breuer, Influence of static and dynamic downwash interactions on multi-quadrotor systems, RSS 2025, "
          "https://arxiv.org/abs/2507.09463",
    carter="D. Carter, L. Bouchard and D. Quinn, Influence of the ground, ceiling, and sidewall on micro-quadrotors, AIAA Journal 59(4), 2021.",
    folk="S. Folk, J. Paulos and V. Kumar, RotorPy: a Python-based multirotor simulator with aerodynamics for education and research, 2023, "
         "https://arxiv.org/abs/2306.04485",
    garanger="K. Garanger et al., The Dodecacopter: a versatile multirotor system of dodecahedron-shaped modules, IEEE Transactions on Robotics 42, 2026, "
             "https://doi.org/10.1109/TRO.2025.3636239",
    video="The Dodecacopter: a versatile multirotor system of dodecahedron-shaped modules, the video of that paper. The film itself jerks, because it "
          "was cut from 30 to 24 pictures a second. The stacks of ten and sixteen, from 3:00 to 3:30, bend by less than 0.1 % of a module's width: "
          "https://www.youtube.com/watch?v=vsBl--5h5zk&t=180s",
)
JETS = "bodies,target,thrust,smoke,ground,air"

STORY = [
    dict(title="Where we started", about="We inherited a simulator for bare drones, with a published model of the air below them.[^zhou]", flights=[
        dict(flight="bare-drone", title="One bare drone hovers well",
             text="One drone alone in the air: what the simulator was made for.",
             show=dict(layers="bodies,target,thrust,speed", plots="height,error")),
        dict(title="Nine side by side, and the air throws them out", beside=True,
             text="The published model was measured for drones far above each other. At the same height its force has no limit. In PyBullet the first drone "
                  "is gone [in less than half a second](0.3). MuJoCo used to show nine drones waiting calmly on the ground: its numbers had blown up, and it "
                  "started over without a word. Two answers to one question is how we caught it, and why every study here now flies on more than "
                  "one physics engine.",
             flights=[dict(flight="thrown-out", heading="PyBullet"), dict(flight="blown-up", heading="MuJoCo")],
             show=dict(layers="bodies,target,thrust,air", plots="speed,height", speed=0.25)),
        dict(flight="first-limit", title="First we gave the air a limit",
             text="A jet can push no harder than the rotor that makes it. With this bound the same nine rise, [dock](5.4) and land. It was a "
                  "patch, and not a measurement, so it did not stay.",
             show=dict(layers="bodies,target,thrust,air,weld", plots="height,air,error"))]),
    dict(title="What we built", about="Caged modules that dock in the air and fly on as one. Here the physics is still ideal: "
                                      "stiff joints, perfect motors, no wind.", flights=[
        dict(flight="six-shapes", title="Six structures in one sky",
             text="Every kind of cage we have, 51 modules in all. One structure after the other takes off, [docks](5.4) and hovers, until "
                  "[all six are in the air](51.6). Then they land together.",
             show=dict(layers="bodies,target", plots="height,error", cam="tour"))]),
    dict(title="Made it real", about="The same structures with flexible joints, motors that lag, batteries that sag and sensors that drift. The jets[^kiran], "
                                     "the ground[^carter] and the drag on the rotors[^folk] now come from published measurements.", flights=[
        dict(flight="pair", title="Two modules find each other", text="The smallest structure, and the quickest test: "
             "they [lock together](5.4) in midair and land as one.",
             show=dict(layers="bodies,target,est,smoke,weld,strain", plots="error,esterr,strain")),
        dict(flight="circle", title="Nine modules fly a mission",
             text="The sample mission: rise, [dock](5.6), [fly two laps](10.6) of a circle two metres wide, and land. They stay within "
                  "6 cm of the path.",
             show=dict(layers=JETS, plots="error,tilt,speed,air")),
        dict(title="Some modules fail, and the others carry them",
             text="All modules along one edge lose half their thrust for half a second. Nobody tells the controller: it only sees the "
                  "structure move, and the other modules push harder.", flights=[
                 dict(flight="three-fail", title="Three of nine",
                      text="[They fail](10.0), and the square tilts by 4 degrees and sinks by 19 cm. It is back [four seconds later](13.9).",
                      show=dict(layers="bodies,target,thrust,speed", plots="height,tilt,thrust", speed=0.5)),
                 dict(flight="four-fail", title="Four of twenty",
                      text="[The same failure](8.9) in a pyramid. It tilts by a third of a degree and sinks by 10 cm.",
                      show=dict(layers="bodies,thrust,speed", plots="height,tilt,thrust", speed=0.5))]),
        dict(flight="same-256", title="The same flight, 256 times",
             text="Gusts, noise and small differences between the modules make every flight come out a little different, so a single one "
                  "proves little. We fly the mission from the top of this page 256 times and count: about five in six hold. All the others "
                  "are lost [while docking](6.7), most of them in a collision. Once the nineteen are one, none is lost.")]),
    dict(title="Breaking it", about="Then we looked for what the design cannot do. Each flight isolates one cause.", flights=[
        dict(flight="three-layers", title="Three layers blow each other apart",
             text="The upper modules push the lower ones down with up to two thirds of a module's weight. [Just before they would dock](5.9) "
                  "the stack comes apart, and [two modules collide](7.2). Half of the modules still fly home.",
             show=dict(layers="bodies,target,smoke,slice,air", plots="air,error,height")),
        dict(flight="no-air", title="Without the air, the stack flies",
             text="The same ten modules with the air switched off, so the air was the cause. They [dock](5.4), [fly two laps](8.6), never more than 4 cm "
                  "off, and land. The stack still trembles a little, by a fraction of a millimetre. That is part of the realism: joints give, motors lag "
                  "and sensors are noisy. Compare it with the real Dodecacopter[^garanger] on film.[^video]",
             show=dict(layers="bodies,target,speed,weld,strain", plots="error,strain,tilt")),
        dict(flight="mixed-sizes", title="Mixed sizes shake loose",
             text="Large modules blow across small ones, and [the tiling never closes](6.3). They keep trying, then "
                  "[give up](10.1), and 11 of 19 fly home.",
             show=dict(layers="bodies,target,smoke,slice,air", plots="air,error")),
        dict(flight="no-position", title="Without a position, two modules part for good",
             text="Each one trusts only its own motion sensor. [From the first second](1.0) they drift apart: 1.3 m after three seconds, "
                  "[12 m after ten](10.0). Neither finds the way home.",
             show=dict(layers="bodies,target,est", plots="esterr,error,speed")),
        dict(flight="slow-motors", title="Slow motors ruin the docking",
             text="A motor needs 72 ms to react. When the controller ignores that, the grid [shakes harder and harder](3.0) until "
                  "[two modules collide](6.0). It never docks.",
             show=dict(layers="bodies,target,thrust,speed", plots="rotor,tilt,error", speed=0.5))]),
]
OPENING = dict(flight="nineteen", title="Nineteen drones. One vehicle.",
               text="They take off alone, dock in the air and fly on as one. The goal is a vehicle that builds itself, to carry what "
                    "no small drone can lift.",
               show=dict(layers="bodies,target,thrust,smoke,ground,weld", plots="height,error,air"))


def flights():
    """Every flight of the story, in the order in which it is told."""
    return [OPENING, *(f for c in STORY for entry in c["flights"] for f in entry.get("flights", [entry]))]


def told(there):
    """STORY for the page: {opening, chapters, notes}. there: the ids of the recordings that are there; `run` of a flight is its id, or None, and then
    the page shows its command. Footnotes are numbered in the order in which the page is read."""
    notes = []

    def text(words):
        def number(m):
            if m[1] not in notes:
                notes.append(m[1])
            return f"[^{notes.index(m[1]) + 1}]"
        return re.sub(r"\[\^(\w+)\]", number, words)

    def out(f):
        show = "".join(f"&{k}={v}" for k, v in f.get("show", {}).items())
        if "flights" in f:
            return dict(title=f["title"], text=text(f["text"]), beside=f.get("beside", False), flights=[out(one) for one in f["flights"]], show=show)
        run = f"{chosen.PREFIX}/{f['flight']}"
        return dict(title=f.get("title", f.get("heading")), text=text(f.get("text", "")), command=chosen.command(chosen.FLIGHTS[f["flight"]]), run=run if run in there else None, show=show)

    opening = out(OPENING)
    chapters = [dict(title=c["title"], about=text(c["about"]), flights=[out(f) for f in c["flights"]]) for c in STORY]
    return dict(opening=opening, chapters=chapters, notes=[SOURCES[n] for n in notes])
