# Contributing

Contributions are welcome: bug reports, formula checks against the
published sources, scanner presets verified against a manufacturer
datasheet, documentation, and examples. This project aims to stay small,
readable, dependency free, and honest about what it does not yet
compute.

## Getting set up

```bash
git clone https://github.com/sajidkabir/lidar-mission-planner.git
cd lidar-mission-planner
python -m venv .venv
source .venv/bin/activate
pip install -e . pytest
pytest -q
```

All tests should pass before you change anything. The package is
pure standard library, so there is nothing else to install.

## Making a change

1. Fork the repository and create a branch from `main`
   (`git checkout -b feature/short-name`).
2. Keep the change focused. One formula, one scanner, or one fix per
   pull request.
3. Add or update tests. A new calculation needs a check against a
   published worked example or a hand-computed case, and the test
   should say where the number came from.
4. A new scanner preset needs its values from the manufacturer's
   published specification, with the source recorded on the record.
   Do not guess a datasheet number.
5. Do not add a dependency without a strong reason. The standard
   library is the whole point.
6. No em dashes or en dashes in any file.
