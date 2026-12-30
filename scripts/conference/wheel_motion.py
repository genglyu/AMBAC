"""Export the five verified larger-wheel-only trajectories for the animation."""

from scripts.conference import fuel, fuel_motion
from scripts.conference.media import OUT, pack


def extract(key, documents):
    slot = (key, 8, "generous")
    runs = documents[fuel.label(*slot)]
    assembly = fuel.checked(slot, runs)
    [(name, choice)] = fuel.selected(slot, runs)
    take = fuel_motion.motion(assembly, name, choice)
    if name != "locked" or any(take["impulse_Ns"]) or "u" in take:
        raise ValueError("Expected a reaction-wheel-only flight")
    take["summary"]["variant"] = "generous"
    pack(OUT / f"replay/rotors-{key}.json", take)


if __name__ == "__main__":
    evidence = fuel.documents()
    for vehicle in ("ball", "zeong", "rx78", "oggo", "zaku"):
        extract(vehicle, evidence)
