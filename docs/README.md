# Feather SDK Documentation

Sphinx docs for the Feather SDK. Published to GitHub Pages via
`featherinc/featherdocs_v1`.

```
docs/
├── Makefile
├── requirements.txt
├── source/
│   ├── conf.py
│   ├── index.md
│   ├── overview.md
│   ├── feathercli.md
│   ├── _static/
│   └── api/                   # one .md shim per documented module
└── scripts/
    ├── generate_versions_html.py
    ├── verify_build.py
    └── publish_to_featherdocs.sh
```

`../CHANGELOG.md` is copied into `source/changelog.md` at build time.

## Build / serve

```bash
cd feathersdk/docs
pip install -r requirements.txt
pip install -e ..              # autodoc needs the SDK importable
make build                     # HTML → _build/html
make serve                     # rebuild, then serve at http://127.0.0.1:8000
make clean
```

Override the serve port with `make serve PORT=8080`.

## Publish

Make sure you have cloned the featherinc/featherdocs_v1 repo at same level as featheros. EG: at 
`featheros/../featherdocs_v1`

```bash
./scripts/publish_to_featherdocs.sh          # make build + verify + rsync to local featherdocs_v1
./scripts/publish_to_featherdocs.sh --push   # also commit and push (updates docs.feather.dev)
./scripts/publish_to_featherdocs.sh --push -m "fix version dropdown"
```
