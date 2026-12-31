#!/usr/bin/env bash
# Regenerate the table and user guide SVGs using fgz, LaTeX and Poppler.
# Usage: bash render.sh /path/to/fgz
set -euo pipefail

fgz_dir=$(cd "${1:?Supply the path to a built fgz checkout}" && pwd)
source_dir=$(cd "$(dirname "$0")" && pwd)
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT

mkdir "$build_dir/panels"
cp "$source_dir"/panels/*.fgz "$build_dir/panels/"
cp "$source_dir"/*.tex "$build_dir/"
cd "$build_dir"

for panel in panels/*.fgz; do
  node "$fgz_dir/packages/fgz-cli/dist/fgz2pdf.js" "$panel" --preamble "$build_dir/preamble.tex"
done

export TEXINPUTS="$fgz_dir/tikz:${TEXINPUTS:-}"
for table in table-*.tex; do
  pdflatex -interaction=nonstopmode -halt-on-error "$table" > /dev/null
  pdftocairo -svg "${table%.tex}.pdf" "$source_dir/${table%.tex}.svg"
done

render_guide() {
  local panel="$1"
  local legend="$2"
  pdflatex -interaction=nonstopmode -halt-on-error -jobname="$panel" \
    "\def\gnssPanelName{$panel}\def\gnssPanelLegend{$legend}\input{guide-panel.tex}" > /dev/null
  pdftocairo -svg "$panel.pdf" "$source_dir/panels/$panel.svg"
}

render_guide PseudorangeFactor '\positionLegend\quad\clockLegend\quad\gnssInputLegend'
render_guide CarrierPhaseFactor '\positionLegend\quad\clockLegend\quad\ambiguityLegend'
render_guide TwoStateClockFactorScalar '\clockLegend'
render_guide UndifferencedPseudorangeFactor '\positionLegend\quad\clockLegend\quad\wetDelayLegend\quad\ionosphereLegend'
render_guide UndifferencedCarrierPhaseFactor '\positionLegend\quad\clockLegend\quad\wetDelayLegend\quad\ionosphereLegend\quad\ambiguityLegend'
render_guide DopplerFactor '\velocityLegend\quad\clockLegend\quad\gnssInputLegend'
render_guide SingleDifferenceDopplerFactor '\velocityLegend\quad\gnssInputLegend'
render_guide DopplerPositionFactor '\positionLegend\quad\velocityLegend\quad\clockLegend\quad\gnssInputLegend'
render_guide SingleDifferenceDopplerPositionFactor '\positionLegend\quad\velocityLegend\quad\gnssInputLegend'
render_guide DifferentialPseudorangeFactor '\positionLegend\quad\clockLegend\quad\correctionLegend'
render_guide DifferentialCarrierPhaseFactor '\positionLegend\quad\clockLegend\quad\correctionLegend\quad\ambiguityLegend'
render_guide ReceiverDifferencePseudorangeFactor '\positionLegend\quad\clockDifferenceLegend\quad\gnssInputLegend'
render_guide ReceiverDifferenceCarrierPhaseFactor '\positionLegend\quad\clockDifferenceLegend\quad\ambiguityLegend\quad\gnssInputLegend'
render_guide SatelliteDifferencePseudorangeFactor '\positionLegend\quad\correctionLegend'
render_guide SatelliteDifferenceCarrierPhaseFactor '\positionLegend\quad\correctionLegend\quad\ambiguityLegend'
render_guide DoubleDifferencePseudorangeFactor '\positionLegend\quad\gnssInputLegend'
render_guide DoubleDifferenceCarrierPhaseFactor '\positionLegend\quad\ambiguityLegend\quad\gnssInputLegend'
render_guide ReceiverBiases '\positionLegend\quad\clockLegend\quad\biasLegend'
render_guide ReceiverBiasesKnownBase '\positionLegend\quad\biasLegend'
render_guide ReceiverBiasesTwoClocks '\positionLegend\quad\clockLegend\quad\biasLegend'
