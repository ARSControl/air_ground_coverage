"""Publication PDF font-embedding contracts."""

from __future__ import annotations

import matplotlib
import matplotlib.pyplot as plt

from evaluation.publication_fonts import (
    PDF_FONT_TYPE,
    PS_FONT_TYPE,
    configure_publication_fonts,
)


def test_publication_fonts_embed_truetype_outlines() -> None:
    matplotlib.rcParams["pdf.fonttype"] = 3
    matplotlib.rcParams["ps.fonttype"] = 3

    configure_publication_fonts()

    assert PDF_FONT_TYPE == 42
    assert PS_FONT_TYPE == 42
    assert matplotlib.rcParams["pdf.fonttype"] == 42
    assert matplotlib.rcParams["ps.fonttype"] == 42


def test_publication_pdf_contains_no_type3_font_dictionary(tmp_path) -> None:
    configure_publication_fonts()
    figure, axis = plt.subplots()
    axis.plot([0.0, 1.0], [0.0, 1.0], label=r"$\mathcal{E}$ estimate")
    axis.set_title(r"Reconstruction $\mathcal{L}$")
    axis.legend()
    output = tmp_path / "font_contract.pdf"
    figure.savefig(output)
    plt.close(figure)

    document = output.read_bytes()
    assert b"/Subtype /Type3" not in document
    assert b"/FontFile2" in document
