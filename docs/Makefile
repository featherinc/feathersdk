# Feather SDK docs (Sphinx). Run from this directory.
#
#   make build  — wipe _build, copy CHANGELOG.md, rebuild HTML
#   make clean  — remove _build and the copied changelog
#   make serve  — rebuild, then serve locally (PORT=8000)

SOURCEDIR      := source
BUILDDIR       := _build
HTMLDIR        := $(BUILDDIR)/html
PORT           ?= 8000
CHANGELOG_SRC  := ../CHANGELOG.md
CHANGELOG_DST  := $(SOURCEDIR)/changelog.md

.PHONY: help build clean serve
.DEFAULT_GOAL := help

help:
	@echo "make build  — wipe $(BUILDDIR), copy CHANGELOG.md, rebuild HTML"
	@echo "make clean  — remove $(BUILDDIR) and $(CHANGELOG_DST)"
	@echo "make serve  — rebuild, then serve at http://127.0.0.1:$(PORT)"

clean:
	rm -rf "$(BUILDDIR)"
	rm -f "$(CHANGELOG_DST)"

build: clean
	cp "$(CHANGELOG_SRC)" "$(CHANGELOG_DST)"
	sphinx-build -W --keep-going -b html "$(SOURCEDIR)" "$(HTMLDIR)"

serve: build
	@echo "Serving $(HTMLDIR) at http://127.0.0.1:$(PORT)"
	python3 -m http.server $(PORT) --bind 127.0.0.1 --directory "$(HTMLDIR)"
