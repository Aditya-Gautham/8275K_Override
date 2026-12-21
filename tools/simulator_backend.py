"""Identify the Python simulator backend loaded by a localhost process."""
import hashlib
from pathlib import Path

TOOLS = Path(__file__).resolve().parent


def backend_revision():
    # Include the checkout identity: two copies of the same code might still
    # be serving different autonomous source files.
    digest = hashlib.sha256(str(TOOLS).encode('utf-8'))
    for path in (Path(__file__), TOOLS/'auton_sim.py', TOOLS/'auton_sim/runner.py',
                 TOOLS/'auton_sim/driver_profile.py'):
        digest.update(path.read_bytes())
    return digest.hexdigest()
