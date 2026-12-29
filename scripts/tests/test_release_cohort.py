"""Regression for a changed manifest that leaves an old version in the release plan."""
import json
from pathlib import Path
import re
import tomllib
import unittest

ROOT = Path(__file__).resolve().parents[2]
# Published by hand, not by the release workflow.
APART = {"electra-review"}


def declared(root):
    """Version of every workspace crate that may be published."""
    workspace = tomllib.loads((root / "Cargo.toml").read_text(encoding="utf-8"))["workspace"]
    versions = {}
    for member in workspace["members"]:
        package = tomllib.loads((root / member / "Cargo.toml").read_text(encoding="utf-8"))["package"]
        if package.get("publish", True) is False:
            continue
        version = package["version"]
        inherited = isinstance(version, dict)
        versions[package["name"]] = workspace["package"]["version"] if inherited else version
    return versions


def planned(root):
    """Versions in the plan of the release workflow, a folded block of JSON."""
    text = (root / ".github" / "workflows" / "rust-release.yml").read_text(encoding="utf-8")
    plans = re.findall(r"cohort-json: >-\n((?:[ ]+\S.*(?:\n|$))+)", text)
    if len(plans) != 1:
        raise ValueError(f"{len(plans)} release plans")
    return json.loads(plans[0])


class ReleaseCohort(unittest.TestCase):
    def test_the_plan_names_the_version_of_every_manifest(self):
        versions = declared(ROOT)
        self.assertLessEqual(APART, versions.keys())
        want = {name: v for name, v in versions.items() if name not in APART}
        self.assertEqual(planned(ROOT), want)


if __name__ == "__main__":
    unittest.main()
