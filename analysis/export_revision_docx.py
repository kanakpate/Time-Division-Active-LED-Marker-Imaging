"""Export Manuscript_Q2Q3_Revision_Draft.md to a simple DOCX (stdlib only)."""

from __future__ import annotations

import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

REPO = Path(__file__).resolve().parents[1]
MD = REPO / "Manuscript_JRM_Full_Revision.md"
OUT = REPO / "Manuscript_JRM_Full_Revision.docx"
# Fallback to earlier short draft if full assembly is missing.
if not MD.is_file():
    MD = REPO / "Manuscript_Q2Q3_Revision_Draft.md"
    OUT = REPO / "Manuscript_Q2Q3_Revision_Draft.docx"


def p_xml(text: str, style: str | None = None) -> str:
    t = escape(text)
    if style:
        return (
            f"<w:p><w:pPr><w:pStyle w:val=\"{style}\"/></w:pPr>"
            f"<w:r><w:t xml:space=\"preserve\">{t}</w:t></w:r></w:p>"
        )
    return f"<w:p><w:r><w:t xml:space=\"preserve\">{t}</w:t></w:r></w:p>"


def main() -> None:
    lines = [ln for ln in MD.read_text(encoding="utf-8").splitlines() if ln.strip()]
    body = []
    for line in lines:
        if line.startswith("# "):
            body.append(p_xml(line[2:], "Heading1"))
        elif line.startswith("## "):
            body.append(p_xml(line[3:], "Heading2"))
        elif line.startswith("### "):
            body.append(p_xml(line[4:], "Heading3"))
        else:
            body.append(p_xml(line))

    document_xml = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<w:document xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main">'
        "<w:body>"
        + "".join(body)
        + "<w:sectPr><w:pgSz w:w=\"12240\" w:h=\"15840\"/>"
        "<w:pgMar w:top=\"1440\" w:right=\"1440\" w:bottom=\"1440\" w:left=\"1440\"/>"
        "</w:sectPr></w:body></w:document>"
    )
    content_types = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="xml" ContentType="application/xml"/>
  <Override PartName="/word/document.xml" ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/>
</Types>"""
    rels = """<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Id="rId1" Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" Target="word/document.xml"/>
</Relationships>"""

    with zipfile.ZipFile(OUT, "w", compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", content_types)
        z.writestr("_rels/.rels", rels)
        z.writestr("word/document.xml", document_xml)
    print(f"Wrote {OUT} ({len(lines)} paragraphs)")


if __name__ == "__main__":
    main()
