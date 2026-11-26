#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = Path("results/projeto-final-vinicius-gustavo.zip")
REQUIRED_FILES = (
    "README.md",
    "requirements.txt",
    "run_project.py",
    "AGENTS.md",
    ".gitignore",
    ".agents/skills/escrita-de-codigo/SKILL.md",
    "tasks.md",
    "docs/proposal.pdf",
    "docs/implementation.md",
    "article/main.tex",
    "article/tables/matched.tex",
    "article/tables/completion.tex",
    "presentation/main.pptx",
    "presentation/main.tex",
    "presentation/roteiro.md",
    "presentation/guia-apresentacao.md",
    "presentation/perguntas-e-respostas.md",
    "presentation/overhead_mapping.mp4",
    "presentation/media/overhead_mapping.png",
    "presentation/simulator_mapping.mp4",
    "presentation/media/simulator_mapping.png",
    "presentation/media/overhead_mapping_realtime.png",
    "presentation/overhead_mapping_realtime.mp4",
    "presentation/media/simulator_mapping_realtime.png",
    "presentation/simulator_mapping_realtime.mp4",
    "presentation/evidence/field_station.zip",
    "presentation/evidence/occluded_trials.zip",
    "presentation/evidence/surface_error.json",
)


def checked_file(path: Path, suffix: str | None = None) -> Path:
    """Accept a regular repository file with the requested extension."""
    if path.is_symlink():
        raise ValueError(f"symbolic links are not package inputs: {path}")
    resolved = path.resolve()
    if not resolved.is_relative_to(REPOSITORY_ROOT):
        raise ValueError(f"package input must be inside the repository: {path}")
    if not resolved.is_file():
        raise FileNotFoundError(f"required package input is missing: {path}")
    if suffix is not None and resolved.suffix.lower() != suffix:
        raise ValueError(f"package input must end in {suffix}: {path}")
    return resolved


def package_members(
    article_pdf: Path, final_scenes: list[Path], presentation_pdf: Path | None = None,
) -> dict[str, Path]:
    """List only the source, documentation and explicit final artifacts."""
    if not final_scenes:
        raise ValueError("at least one exported final scene is required")
    members = {
        name: checked_file(REPOSITORY_ROOT / name)
        for name in REQUIRED_FILES
    }
    for folder in ("src", "scripts", "tests"):
        for candidate in sorted((REPOSITORY_ROOT / folder).rglob("*.py")):
            relative_parts = candidate.relative_to(REPOSITORY_ROOT).parts
            if any(part.startswith(".") for part in relative_parts):
                continue
            source = checked_file(candidate, ".py")
            members[str(candidate.relative_to(REPOSITORY_ROOT))] = source
    for candidate in sorted((REPOSITORY_ROOT / "scenes").rglob("*.ttt")):
        relative_parts = candidate.relative_to(REPOSITORY_ROOT).parts
        if any(part.startswith(".") for part in relative_parts):
            continue
        source = checked_file(candidate, ".ttt")
        members[str(candidate.relative_to(REPOSITORY_ROOT))] = source
    for scene in final_scenes:
        source = checked_file(scene, ".ttt")
        if source.is_relative_to(REPOSITORY_ROOT / "scenes"):
            archive_name = str(source.relative_to(REPOSITORY_ROOT))
        else:
            archive_name = f"scenes/final/{source.name}"
        previous = members.get(archive_name)
        if previous is not None and previous != source:
            raise ValueError(f"two scenes use the same archive name: {archive_name}")
        members[archive_name] = source
    for folder in ("article/figures", "presentation/figures"):
        for candidate in sorted((REPOSITORY_ROOT / folder).rglob("*")):
            if candidate.suffix.lower() in (".jpg", ".png", ".pdf", ".svg"):
                source = checked_file(candidate)
                members[str(candidate.relative_to(REPOSITORY_ROOT))] = source
    documents = {"article": article_pdf}
    if presentation_pdf is not None:
        documents["presentation"] = presentation_pdf
    for name, document in documents.items():
        selected_pdf = checked_file(document, ".pdf")
        with selected_pdf.open("rb") as stream:
            if stream.read(5) != b"%PDF-":
                raise ValueError(f"the selected {name} is not a PDF")
        members[f"{name}/main.pdf"] = selected_pdf
    return members


def create_package(
    article_pdf: Path, final_scenes: list[Path], output: Path = DEFAULT_OUTPUT,
    presentation_pdf: Path | None = None,
) -> Path:
    """Write an exclusive ZIP after validating every input path."""
    destination = output.resolve()
    if not destination.is_relative_to(REPOSITORY_ROOT / "results"):
        raise ValueError("the ZIP must be saved inside repository results/")
    if destination.exists():
        raise FileExistsError(f"refusing to overwrite an existing ZIP: {destination}")
    members = package_members(article_pdf, final_scenes, presentation_pdf)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(destination, mode="x", compression=ZIP_DEFLATED) as archive:
        for name, source in sorted(members.items()):
            archive.write(source, arcname=name)
    with ZipFile(destination, mode="r") as archive:
        damaged_member = archive.testzip()
    if damaged_member is not None:
        raise ValueError(f"ZIP integrity check failed for: {damaged_member}")
    return destination


def main() -> None:
    """Parse the final article and scene selections for packaging."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--article-pdf", type=Path, required=True)
    parser.add_argument("--presentation-pdf", type=Path)
    parser.add_argument("--scene", type=Path, action="append", required=True)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    arguments = parser.parse_args()
    try:
        destination = create_package(
            arguments.article_pdf, arguments.scene, arguments.output,
            presentation_pdf=arguments.presentation_pdf,
        )
    except (FileNotFoundError, FileExistsError, ValueError) as error:
        parser.error(str(error))
    print(f"Created {destination}")


if __name__ == "__main__":
    main()
