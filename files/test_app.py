import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import app as files_app  # noqa: E402
import warnings  # noqa: E402
warnings.simplefilter("ignore", ResourceWarning)     # the test client leaves send_file responses open


class FilesTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name) / "root"
        (root / "a" / "b").mkdir(parents=True)
        (root / "a" / "notes.txt").write_text("hello")
        (root / "a" / "log.jsonl").write_text('{"x": 1}\n')
        (root / "a" / "pic.png").write_bytes(b"\x89PNG\r\n\x1a\n")
        (root / "a" / "blob.bin").write_bytes(b"\x00\x01")
        (root / ".git").mkdir()
        (Path(self.tmp.name) / "secret.txt").write_text("outside")
        os.symlink(Path(self.tmp.name) / "secret.txt", root / "a" / "escape.txt")
        self.old_root, files_app.ROOT = files_app.ROOT, root
        self.c = files_app.app.test_client()

    def tearDown(self):
        files_app.ROOT = self.old_root
        self.tmp.cleanup()

    def test_root_lists_folders_first_and_hides_dot_entries(self):
        d = self.c.get("/api/list").get_json()
        self.assertEqual(d["path"], "")
        self.assertEqual([e["name"] for e in d["entries"]], ["a"])

    def test_folder_listing(self):
        d = self.c.get("/api/list?path=a").get_json()
        names = [e["name"] for e in d["entries"]]
        self.assertEqual(names[0], "b")                      # folders first
        self.assertIn("notes.txt", names)
        self.assertNotIn("escape.txt", names)          # symlink out of the root isn't listed
        self.assertEqual(next(e for e in d["entries"] if e["name"] == "notes.txt")["size"], 5)

    def test_cannot_leave_the_root(self):
        self.assertEqual(self.c.get("/api/list?path=..").status_code, 404)
        self.assertEqual(self.c.get("/raw/../secret.txt").status_code, 404)
        self.assertEqual(self.c.get("/raw/a/escape.txt").status_code, 404)     # symlink pointing outside

    def test_text_files_show_in_the_browser(self):
        r = self.c.get("/raw/a/log.jsonl")
        self.assertEqual(r.status_code, 200)
        self.assertTrue(r.content_type.startswith("text/plain"))
        self.assertNotIn("attachment", r.headers.get("Content-Disposition", ""))

    def test_pictures_keep_their_type_and_download_is_an_attachment(self):
        self.assertEqual(self.c.get("/raw/a/pic.png").content_type, "image/png")
        r = self.c.get("/raw/a/pic.png?download=1")
        self.assertIn("attachment", r.headers["Content-Disposition"])

    def test_unknown_binary_is_octet_stream(self):
        self.assertEqual(self.c.get("/raw/a/blob.bin").content_type, "application/octet-stream")

    def test_missing_is_404(self):
        self.assertEqual(self.c.get("/api/list?path=nope").status_code, 404)
        self.assertEqual(self.c.get("/raw/a/nope.txt").status_code, 404)


    def up(self, path, name, data=b"video bytes"):
        return self.c.post("/api/upload", query_string={"path": path, "name": name}, data=data)

    def test_upload_into_the_folder_never_overwrites(self):
        root = files_app.ROOT
        r = self.up("a", "notes.txt", b"new")
        self.assertEqual(r.status_code, 200)
        self.assertEqual(r.get_json()["name"], "notes_1.txt")
        self.assertEqual((root / "a" / "notes.txt").read_text(), "hello")      # the old one is untouched
        self.assertEqual((root / "a" / "notes_1.txt").read_text(), "new")
        self.assertEqual(self.up("", "walk.mp4").get_json()["name"], "walk.mp4")   # the root folder too
        self.assertFalse(any(p.name.endswith(".part") for p in root.rglob("*")))

    def test_upload_name_is_only_a_name(self):
        r = self.up("a", "../../evil.txt")
        self.assertEqual(r.get_json()["name"], "evil.txt")
        self.assertTrue((files_app.ROOT / "a" / "evil.txt").exists())
        self.assertEqual(self.up("a", ".bashrc").status_code, 400)

    def test_upload_refuses_hidden_outside_and_missing_folders(self):
        self.assertEqual(self.up(".git", "x.txt").status_code, 403)
        self.assertIn(self.up("..", "x.txt").status_code, (403, 404))
        self.assertEqual(self.up("a/../..", "x.txt").status_code, 403)
        self.assertEqual(self.up("nope", "x.txt").status_code, 404)
        self.assertEqual(self.up("a/notes.txt", "x.txt").status_code, 400)
        self.assertFalse((files_app.ROOT / ".git" / "x.txt").exists())

    def test_upload_refused_when_the_disk_would_get_too_full(self):
        old, files_app.KEEP_FREE = files_app.KEEP_FREE, 1 << 62
        try:
            self.assertEqual(self.up("a", "big.mp4").status_code, 507)
        finally:
            files_app.KEEP_FREE = old
        self.assertFalse((files_app.ROOT / "a" / "big.mp4").exists())


if __name__ == "__main__":
    unittest.main()
