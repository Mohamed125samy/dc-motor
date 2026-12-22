# Phase 2 report: how to build it in VS Code

1. Install **MiKTeX** (Windows) or **TeX Live** / **MacTeX**. With MiKTeX, set *Install missing packages on the fly* to **Yes**.
2. In VS Code install the extension **LaTeX Workshop**.
3. **File → Open Folder** → this folder (`report`), then open `Phase2_Report.tex`.
4. **Ctrl+Alt+B** builds the PDF, **Ctrl+Alt+V** shows it (Cmd+Option on a Mac).

Without the extension, run this three times in the VS Code terminal:

```bash
pdflatex Phase2_Report.tex
```

| Folder | Content |
|---|---|
| `figures/` | all figures |
| `photos/` | your photos; file names in `photos/README.md`, picked up automatically |
| `generated/` | numbers and table rows written by `../analysis/make_report_figures.py` |
| `code/` | copies of the listed code, refreshed by the same script |

`-----` in the PDF marks data that is not available yet (search for `\unknown` in the `.tex` file).
