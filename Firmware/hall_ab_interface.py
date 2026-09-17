"""Add the bench-only interface without changing the stable interface definition."""
import argparse
import copy
from pathlib import Path

import yaml


def merge(base, extension):
    result = copy.deepcopy(base)
    for key, value in extension.items():
        if key not in result:
            result[key] = copy.deepcopy(value)
        elif isinstance(result[key], dict) and isinstance(value, dict):
            result[key] = merge(result[key], value)
        else:
            raise ValueError("Hall+AB extension must not replace an existing field: " + key)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base", type=Path)
    parser.add_argument("extension", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    result = merge(yaml.safe_load(args.base.read_text()), yaml.safe_load(args.extension.read_text()))
    args.output.write_text(yaml.safe_dump(result, sort_keys=False, allow_unicode=True))
