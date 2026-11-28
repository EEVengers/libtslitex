#!/usr/bin/env python

project = "libtslitex"
copyright = "2026, Nate Meyer"
author = "Nate Meyer"
release = ""

language = "en"

extensions = [
    "sphinx_copybutton",
    "sphinx_inline_tabs",
    "breathe",
    "sphinx.ext.graphviz"
]

html_theme = "furo"

exclude_patterns = [
    "html",
    "build"
]

copybutton_prompt_is_regexp = True
copybutton_prompt_text = r">>> |\.\.\. |\$ |> "
copybutton_empty_lines = False

default_language = "c"
cpp_id_attributes = [
    '_Atomic'
]

breathe_projects = {"libtslitex": "build/doxyxml"}
breathe_default_project = "libtslitex"
