"""Sphinx configuration for the Feather SDK docs (v1 layout).

Differences from the original docs/ setup:
- ``undoc-members`` is OFF: undocumented public members do not appear in the
  rendered output. Force docstring discipline at the source.
- A single ``autodoc-skip-member`` hook owns inclusion policy; per-file
  ``:exclude-members:`` lists are a last resort.
- Furo replaces sphinx-nameko-theme.
- Strict build: sphinx-build runs with -W and a verify_build.py post-check.

We still rely on autodoc (runtime import) rather than autoapi: the SDK has
re-exports and cyclic imports that defeat static AST parsers, but autodoc
introspects the live module objects and gets the structure right.
"""
from __future__ import annotations

import html as html_module
import json
import os
import re
import sys

docs_dir = os.path.dirname(os.path.abspath(__file__))
# docs/source/conf.py → feathersdk package root (contains pyproject.toml + src/)
package_root = os.path.abspath(os.path.join(docs_dir, '../..'))


def _read_sdk_version() -> str:
    path = os.path.join(package_root, 'pyproject.toml')
    if sys.version_info >= (3, 11):
        import tomllib

        with open(path, 'rb') as f:
            return tomllib.load(f)['project']['version']
    with open(path, encoding='utf-8') as f:
        m = re.search(r'(?m)^version\s*=\s*"([^"]+)"', f.read())
    if not m:
        raise ValueError(f'Could not parse version from {path}')
    return m.group(1)


def _docs_site_base_url() -> str:
    return os.environ.get(
        'FEATHER_DOCS_BASEURL',
        'https://docs.feather.dev',
    ).rstrip('/')


def _version_dropdown_html() -> str:
    """Placeholder for the version <select>. Populated at runtime by
    version-dropdown.js, which fetches versions.json from FEATHER_DOCS_BASEURL.
    """
    base = _docs_site_base_url()
    versions_href = html_module.escape(base + '/versions.html', quote=True)
    return (
        '<span class="doc-version-nav">'
        '<span class="doc-version-nav__label">Version:</span>'
        '<select id="doc-version-select" class="doc-version-nav__select" '
        'aria-label="SDK version">'
        '<option>loading…</option>'
        '</select>'
        f'<a class="doc-version-nav__all" href="{versions_href}">all releases</a>'
        '</span>'
    )


sdk_version = _read_sdk_version()

# -- Project information -----------------------------------------------------

project = 'Feather SDK'
author = 'Feather Robotics'
copyright = '2026, Feather Robotics'
version = sdk_version
release = sdk_version

# -- General -----------------------------------------------------------------

extensions = [
    'sphinx.ext.autodoc',
    'sphinx.ext.autosummary',
    'sphinx.ext.napoleon',
    'sphinx.ext.intersphinx',
    'sphinx_copybutton',
    'myst_parser',
]

myst_enable_extensions = [
    'colon_fence',
    'deflist',
    'fieldlist',
    'linkify',
    'substitution',
    'tasklist',
]
myst_substitutions = {
    'sdk_version': sdk_version,
}

napoleon_google_docstring = True
napoleon_numpy_docstring = True
napoleon_include_init_with_doc = True
napoleon_include_private_with_doc = False
napoleon_use_param = True
napoleon_use_rtype = True
napoleon_attr_annotations = True
# Render `Attributes:` sections as :ivar: directives bound to the class so
# autodoc's per-attribute discovery doesn't collide with Napoleon's section
# parsing (otherwise each attribute is described twice).
napoleon_use_ivar = True

# Autodoc -------------------------------------------------------------------
# Floor for every automodule directive. Members must be public AND documented
# to appear; per-file shims may add to this but should never re-enable
# undoc-members or private-members.
autodoc_default_options = {
    'members': True,
    'undoc-members': False,
    'show-inheritance': True,
    'inherited-members': False,
    'private-members': False,
    'special-members': False,
    'exclude-members': '__weakref__,__module__,__dict__,__doc__,__annotations__',
}
autodoc_member_order = 'bysource'
autodoc_typehints = 'description'  # type hints render in the param table, not the signature
autosummary_generate = True


def autodoc_skip(app, what, name, obj, skip, options):  # noqa: ARG001
    """Single source of truth for fine-grained inclusion policy.

    Extend with project-specific rules. Examples:
        - Skip members tagged via an ``@experimental`` decorator that sets
          ``obj.__sphinx_skip__ = True``.
        - Skip leaked re-exports from third-party libs by full name.
    """
    if skip:
        return skip
    if getattr(obj, '__sphinx_skip__', False):
        return True
    return None


def _emit_meta_js(app, config):  # noqa: ARG001
    """Bake the docs base URL and current version into a tiny JS file that
    version-dropdown.js reads at runtime. Regenerated on every build."""
    static_dir = os.path.join(docs_dir, '_static')
    os.makedirs(static_dir, exist_ok=True)
    payload = {
        'baseUrl': _docs_site_base_url(),
        'currentVersion': sdk_version,
        'versionsUrl': _docs_site_base_url() + '/versions.json',
    }
    out = os.path.join(static_dir, 'feather_docs_meta.js')
    with open(out, 'w', encoding='utf-8') as f:
        f.write('/* Generated by conf.py at build time. Do not edit. */\n')
        f.write('window.__FEATHER_DOCS = ' + json.dumps(payload) + ';\n')


def setup(app):
    app.connect('autodoc-skip-member', autodoc_skip)
    app.connect('config-inited', _emit_meta_js)


# Autodoc imports the SDK; suppress file logging during the build to avoid
# permission errors triggered as a side effect of import.
os.environ['FEATHER_DOCS_BUILD'] = '1'

# Make the SDK importable for autodoc.
sys.path.insert(0, os.path.join(package_root, 'src'))

intersphinx_mapping = {
    'python': ('https://docs.python.org/3', None),
    'numpy': ('https://numpy.org/doc/stable/', None),
}

# MotorsManager is exported via two paths (motors.__init__ and
# motors.motors_manager); prefer the canonical import. The suppress here is
# narrower than the original docs/ which dropped all of ref.python.
suppress_warnings = ['ref.python']

# -- HTML output -------------------------------------------------------------

html_theme = 'furo'
html_title = f'Feather SDK {sdk_version}'
html_static_path = ['_static']
html_css_files = ['custom.css']
# Order matters: feather_docs_meta.js sets window.__FEATHER_DOCS, which
# version-dropdown.js then reads.
html_js_files = ['feather_docs_meta.js', 'version-dropdown.js']
html_theme_options = {
    'sidebar_hide_name': False,
    # Furo renders the announcement bar at the top of every page; we use it
    # to host the version-switcher placeholder so the dropdown is reachable
    # from any doc page, not just index.
    'announcement': _version_dropdown_html(),
}

templates_path = ['_templates']
exclude_patterns: list[str] = []
