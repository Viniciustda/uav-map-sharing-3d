"""test_package_submission.py: verify submission archive selection.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import unittest
from unittest.mock import patch


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
SPECIFICATION = spec_from_file_location(
    "package_submission", REPOSITORY_ROOT / "scripts" / "package_submission.py",
)
PACKAGE = module_from_spec(SPECIFICATION)
SPECIFICATION.loader.exec_module(PACKAGE)


class PackageSubmissionTests(unittest.TestCase):
    """Check the package whitelist without writing a submission ZIP.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Reject missing final files and unrestricted directory contents.
    """

    def test_members_include_required_files_and_only_selected_artifacts(self) -> None:
        """Keep results and local runtime content out of the archive.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Collect source files and an explicitly selected scene and PDF.
        @param self - test case
        """
        members = PACKAGE.package_members(
            REPOSITORY_ROOT / "docs" / "proposal.pdf",
            [REPOSITORY_ROOT / "scenes" / "prototype.ttt"],
        )
        self.assertIn("README.md", members)
        self.assertIn(".gitignore", members)
        self.assertIn("tasks.md", members)
        self.assertIn("run_project.py", members)
        self.assertIn("article/main.pdf", members)
        self.assertEqual(
            members["presentation/main.pptx"],
            REPOSITORY_ROOT / "presentation" / "main.pptx",
        )
        self.assertNotIn("presentation/main.pdf", members)
        self.assertIn("scripts/package_submission.py", members)
        self.assertIn("tests/test_package_submission.py", members)
        self.assertIn("scenes/prototype.ttt", members)
        self.assertIn("scenes/field_station.ttt", members)
        self.assertIn("presentation/figures/field_station.jpg", members)
        self.assertIn("presentation/roteiro.md", members)
        for stem in ("overhead_mapping", "simulator_mapping"):
            self.assertIn(f"presentation/{stem}.mp4", members)
            self.assertIn(f"presentation/media/{stem}.png", members)
        for name in ("surface_error.json", "field_station.zip", "occluded_trials.zip"):
            self.assertIn(f"presentation/evidence/{name}", members)
        self.assertTrue(all(
            not name.startswith(("results/", ".runtime/", ".venv/", ".git/"))
            for name in members
        ))

    def test_optional_presentation_is_validated_and_included(self) -> None:
        """Package the selected slide PDF under its stable archive path.

        @author Gustavo Ferreira Dias
        @date Nov 22, 2026
        @brief Check optional slide selection and reject non-PDF input.
        @param self - test case
        """
        pdf = REPOSITORY_ROOT / "docs" / "proposal.pdf"
        scenes = [REPOSITORY_ROOT / "scenes" / "prototype.ttt"]
        members = PACKAGE.package_members(pdf, scenes, presentation_pdf=pdf)
        self.assertEqual(members["presentation/main.pdf"], pdf)
        with self.assertRaises(ValueError):
            PACKAGE.package_members(pdf, scenes, REPOSITORY_ROOT / "README.md")

    def test_missing_article_and_final_scene_are_rejected(self) -> None:
        """Require final artifacts before creating a ZIP.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Refuse absent PDFs and absent final-scene selections.
        @param self - test case
        """
        with self.assertRaises(ValueError):
            PACKAGE.package_members(REPOSITORY_ROOT / "docs" / "proposal.pdf", [])
        with self.assertRaises(FileNotFoundError):
            PACKAGE.package_members(
                REPOSITORY_ROOT / "article" / "missing.pdf",
                [REPOSITORY_ROOT / "scenes" / "prototype.ttt"],
            )

    def test_output_must_be_new_and_inside_results(self) -> None:
        """Protect existing files and locations outside generated results.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Reject unsafe destinations before collecting source files.
        @param self - test case
        """
        article = REPOSITORY_ROOT / "docs" / "proposal.pdf"
        scenes = [REPOSITORY_ROOT / "scenes" / "prototype.ttt"]
        with self.assertRaises(ValueError):
            PACKAGE.create_package(article, scenes, REPOSITORY_ROOT / "submission.zip")
        with patch.object(Path, "exists", return_value=True):
            with self.assertRaises(FileExistsError):
                PACKAGE.create_package(
                    article, scenes,
                    REPOSITORY_ROOT / "results" / "existing.zip",
                )

    def test_created_archive_is_checked_for_corruption(self) -> None:
        """Check archive contents after the writer closes without making a ZIP.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Reject a damaged member reported by the ZIP reader.
        @param self - test case
        """
        output = REPOSITORY_ROOT / "results" / "test-package-integrity.zip"
        with patch.object(PACKAGE, "package_members", return_value={}), \
                patch.object(PACKAGE, "ZipFile") as zip_file, \
                patch.object(Path, "mkdir"), \
                patch.object(Path, "exists", return_value=False):
            zip_file.return_value.__enter__.return_value.testzip.return_value = (
                "README.md"
            )
            with self.assertRaisesRegex(ValueError, "ZIP integrity check failed"):
                PACKAGE.create_package(
                    REPOSITORY_ROOT / "docs" / "proposal.pdf",
                    [REPOSITORY_ROOT / "scenes" / "prototype.ttt"],
                    output,
                )
            self.assertEqual(zip_file.call_count, 2)
            zip_file.return_value.__enter__.return_value.testzip.assert_called_once()


if __name__ == "__main__":
    unittest.main()
