"""Sphinx configuration for Robo Cloud Studio documentation (Read the Docs)."""
import os
import re

project = "Robo Cloud Studio"
author = "Robo Cloud Studio"
copyright = "Robo Cloud Studio"

# Read version from package.json in repository root
try:
    with open(os.path.join(os.path.dirname(__file__), "..", "package.json"), encoding="utf-8") as f:
        m = re.search(r'"version"\s*:\s*"([^"]+)"', f.read())
        release = m.group(1) if m else "0.1.0"
except OSError:
    release = "0.1.0"
version = release

extensions = ["myst_parser", "sphinx_copybutton", "sphinx.ext.autosectionlabel"]
myst_enable_extensions = ["colon_fence", "deflist", "tasklist", "substitution", "attrs_inline"]
myst_heading_anchors = 3
autosectionlabel_prefix_document = True
suppress_warnings = ["autosectionlabel.*", "myst.header"]
source_suffix = {".md": "markdown", ".rst": "restructuredtext"}
master_doc = "index"
exclude_patterns = ["_build", "Thumbs.db", ".DS_Store"]
language = "en"

html_theme = "sphinx_rtd_theme"
html_title = "Robo Cloud Studio documentation"
html_theme_options = {
    "navigation_depth": 4,
    "collapse_navigation": False,
    "sticky_navigation": True,
    "titles_only": False,
    "logo_only": False,
}
html_static_path = ["_static"]
html_css_files = ["custom.css"]
html_show_sourcelink = True
html_context = {
    "display_github": True,
    "github_user": "madinsher",
    "github_repo": "robo-cloud-studio",
    "github_version": "main",
    "conf_py_path": "/docs/",
}
