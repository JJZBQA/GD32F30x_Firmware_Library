import os
import sys
import argparse
import re


def extract_text_pdfplumber(pdf_path):
    try:
        import pdfplumber
    except ImportError:
        return None

    text_pages = []
    with pdfplumber.open(pdf_path) as pdf:
        for i, page in enumerate(pdf.pages):
            text = page.extract_text()
            if text:
                text_pages.append((i + 1, text))
            tables = page.extract_tables()
            if tables:
                for ti, table in enumerate(tables):
                    if table:
                        md_table = _table_to_markdown(table)
                        text_pages.append((i + 1, f"\n[Table {ti + 1}]\n{md_table}\n"))
    return text_pages


def extract_text_pymupdf(pdf_path):
    try:
        import fitz
    except ImportError:
        return None

    text_pages = []
    doc = fitz.open(pdf_path)
    for i in range(len(doc)):
        page = doc[i]
        text = page.get_text()
        if text.strip():
            text_pages.append((i + 1, text))
    doc.close()
    return text_pages


def extract_text_pdfminer(pdf_path):
    try:
        from pdfminer.high_level import extract_text
    except ImportError:
        return None

    full_text = extract_text(pdf_path)
    lines = full_text.splitlines()
    text_pages = []
    buf = []
    for line in lines:
        if line.startswith("\f"):
            text_pages.append((len(text_pages) + 1, "\n".join(buf)))
            buf = []
        else:
            buf.append(line)
    if buf:
        text_pages.append((len(text_pages) + 1, "\n".join(buf)))
    return text_pages


def _table_to_markdown(table):
    if not table or not table[0]:
        return ""
    header = table[0]
    separator = ["---"] * len(header)
    md = "| " + " | ".join(str(c or "") for c in header) + " |\n"
    md += "| " + " | ".join(separator) + " |\n"
    for row in table[1:]:
        row = [str(c or "") for c in row]
        row += [""] * (len(header) - len(row))
        md += "| " + " | ".join(row[:len(header)]) + " |\n"
    return md


def convert(pdf_path, output_path=None, backend="auto"):
    if not os.path.isfile(pdf_path):
        print(f"[ERROR] File not found: {pdf_path}")
        sys.exit(1)

    backends = []
    if backend == "auto":
        backends = [
            ("pdfplumber", extract_text_pdfplumber),
            ("PyMuPDF", extract_text_pymupdf),
            ("pdfminer", extract_text_pdfminer),
        ]
    elif backend == "pdfplumber":
        backends = [("pdfplumber", extract_text_pdfplumber)]
    elif backend == "pymupdf":
        backends = [("PyMuPDF", extract_text_pymupdf)]
    elif backend == "pdfminer":
        backends = ("pdfminer", extract_text_pdfminer)
        backends = [backends]
    else:
        print(f"[ERROR] Unknown backend: {backend}")
        sys.exit(1)

    text_pages = None
    used = None
    for name, func in backends:
        result = func(pdf_path)
        if result:
            text_pages = result
            used = name
            break

    if not text_pages:
        print("[ERROR] No text could be extracted. Try installing a backend:")
        print("  pip install pdfplumber")
        print("  pip install PyMuPDF")
        print("  pip install pdfminer.six")
        sys.exit(1)

    md_lines = []
    md_lines.append(f"# {os.path.basename(pdf_path)}")
    md_lines.append(f"")
    md_lines.append(f"> Extracted by: {used}")
    md_lines.append(f"> Total pages: {len(text_pages)}")
    md_lines.append(f"")
    md_lines.append("---")
    md_lines.append("")

    for page_num, text in text_pages:
        md_lines.append(f"## Page {page_num}")
        md_lines.append("")
        md_lines.append(text.strip())
        md_lines.append("")
        md_lines.append("---")
        md_lines.append("")

    md_content = "\n".join(md_lines)

    if output_path is None:
        base = os.path.splitext(pdf_path)[0]
        output_path = base + ".md"

    with open(output_path, "w", encoding="utf-8") as f:
        f.write(md_content)

    print(f"[OK] Converted: {pdf_path}")
    print(f"     Output:   {output_path}")
    print(f"     Backend:  {used}")
    print(f"     Pages:    {len(text_pages)}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert PDF to Markdown")
    parser.add_argument("pdf", nargs="?", default="ESP01s_AT.pdf", help="Path to PDF file")
    parser.add_argument("-o", "--output", help="Output markdown file path")
    parser.add_argument(
        "-b", "--backend",
        choices=["auto", "pdfplumber", "pymupdf", "pdfminer"],
        default="auto",
        help="Extraction backend (default: auto)",
    )
    args = parser.parse_args()
    convert(args.pdf, args.output, args.backend)
