#!/usr/bin/env python3
"""
Batch-omvandlare för OpenCV Haar XML -> .cascade (OpenMV-format).

Antaganden om struktur:
- denna fil ligger i projektroten
- källfiler:  ./data/haarcascades/*.xml
- konverterare: ./data/haar2c.py
- ut:          ./data/haarcascades_bin/*.cascade
"""

from pathlib import Path
import importlib.util
import sys
import traceback

# ---- Konfig ----
PROJECT_ROOT = Path(__file__).resolve().parent
XML_DIR = PROJECT_ROOT / "data" / "haarcascades"
CONVERTER_PATH = PROJECT_ROOT / "data" / "haar2c.py"
OUTPUT_DIR = PROJECT_ROOT / "data" / "haarcascades_bin"
STAGES = 0  # 0 => använd max antal steg i kaskaden


def load_module_from_path(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    if spec is None or spec.loader is None:
        raise ImportError(f"Kunde inte ladda modul från {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)  # type: ignore[attr-defined]
    return module


def main():
    if not XML_DIR.is_dir():
        print(f"❌ Hittar inte katalogen med XML: {XML_DIR}")
        sys.exit(1)
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    try:
        haar2c = load_module_from_path("haar2c", CONVERTER_PATH)
    except Exception as e:
        print(f"❌ Kunde inte importera konverteraren: {CONVERTER_PATH}\n{e}")
        sys.exit(1)

    xml_files = sorted(XML_DIR.glob("*.xml"))
    if not xml_files:
        print(f"⚠️  Inga .xml hittades i {XML_DIR}")
        sys.exit(0)

    ok, fail = 0, 0
    print(f"🔧 Konverterar {len(xml_files)} kaskader…\n")
    for xml in xml_files:
        base = xml.stem
        out_base = OUTPUT_DIR / base  # haar2c.py lägger själv till .cascade
        try:
            # Kör samma väg som CLI: generera binär kaskad (ny/old format hanteras internt)
            haar2c.cascade_binary_universal(str(xml), STAGES, str(out_base))
            print(f"✅ {base}.xml  ->  {out_base.name}.cascade")
            ok += 1
        except Exception:
            print(f"❌ {base}.xml misslyckades:\n{traceback.format_exc()}")
            fail += 1

    print(f"\nKlart. ✔️ {ok} lyckades, ✖️ {fail} misslyckades.")
    print(f"Utdata: {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
