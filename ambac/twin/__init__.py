"""Installed free-floating vehicles. VEHICLES indexes the two biped studies."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results" / "twin"
VEHICLES = ("rx78", "zaku")
