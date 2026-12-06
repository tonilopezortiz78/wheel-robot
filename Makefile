PROJECT  := wheel_robot
DOC      := DESIGN
SHELL    := /bin/bash
PANDOC   ?= pandoc

.PHONY: pdf clean open licenses help

help:
	@echo "Targets:"
	@echo "  make pdf        - build $(DOC).pdf from $(DOC).md"
	@echo "  make open       - open the PDF in the default viewer"
	@echo "  make clean      - remove generated artefacts"
	@echo "  make licenses   - list the open-source licences used"

pdf: $(DOC).pdf

$(DOC).pdf: $(DOC).md Makefile
	$(PANDOC) $(DOC).md -o $(DOC).pdf \
		--pdf-engine=xelatex \
		--toc \
		--toc-depth=2 \
		--number-sections \
		-V geometry:margin=2.2cm \
		-V mainfont="DejaVu Sans" \
		-V monofont="DejaVu Sans Mono" \
		-V colorlinks=true \
		-V linkcolor="MidnightBlue" \
		-V urlcolor="MidnightBlue" \
		-V title="Heavy-Payload Cargo Wheel Robot" \
		-V subtitle="Design Document v0.2" \
		-V author="tony" \
		-V date="\\today"
	@echo "Built $(DOC).pdf"

open: $(DOC).pdf
	xdg-open $(DOC).pdf 2>/dev/null >/dev/null &

clean:
	rm -f $(DOC).pdf $(DOC).tex $(DOC).aux $(DOC).log $(DOC).out $(DOC).toc

licenses:
	@echo "Open-source components used by this project:"
	@echo "  - ROS 2 Jazzy (Apache-2.0 / BSD)"
	@echo "  - FreeCAD 1.1 (LGPL-2)"
	@echo "  - Gazebo Sim Harmonic (Apache-2.0)"
	@echo "  - Nav2, slam_toolbox (Apache-2.0 / BSD)"
	@echo "  - Foxglove Studio / Bridge (MPL-2.0)"
	@echo "  - hoverboard-firmware-hack (GPL-3.0)"
	@echo "  - Bipropellant (GPL-3.0)"
	@echo "  - hoverboard-driver (MIT)"
	@echo "  - micro-ROS (Apache-2.0)"
	@echo "  - ESP32 Arduino core (LGPL-2.1)"
	@echo "  - Ubuntu 24.04 (various open)"
