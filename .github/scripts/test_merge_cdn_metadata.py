"""Tests for merge_cdn_metadata.py, run against a local web server that stands in for the CDN.

Usage: python3 -m unittest discover -s .github/scripts -v
"""

import contextlib
import hashlib
import io
import tempfile
import threading
import unittest
import urllib.error
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from unittest import mock

import merge_cdn_metadata

CORE = "yapl/yapl-core/maven-metadata.xml"
COMMANDS3 = "yapl/yapl-commands3/maven-metadata.xml"


def metadata(*versions):
    """A maven-metadata.xml like the ones Gradle writes. The last version is the latest."""
    listed = "\n".join(f"      <version>{v}</version>" for v in versions)
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<metadata>
  <groupId>yapl</groupId>
  <artifactId>yapl-core</artifactId>
  <versioning>
    <latest>{versions[-1]}</latest>
    <release>{versions[-1]}</release>
    <versions>
{listed}
    </versions>
    <lastUpdated>20261223140000</lastUpdated>
  </versioning>
</metadata>
""".encode()


class FakeCdn(BaseHTTPRequestHandler):
    """Serves server.replies: a list of (status, body) per path. The last one repeats."""

    def do_GET(self):
        self.server.requests.append((self.path, self.headers["User-Agent"]))
        replies = self.server.replies.get(self.path, [(404, b"")])
        status, body = replies.pop(0) if len(replies) > 1 else replies[0]
        self.send_response(status)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


class MergeCdnMetadataTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.repo = Path(folder.name)

        self.cdn = HTTPServer(("127.0.0.1", 0), FakeCdn)
        self.cdn.replies = {}
        self.cdn.requests = []
        thread = threading.Thread(target=self.cdn.serve_forever, kwargs={"poll_interval": 0.01})
        thread.start()
        self.addCleanup(self.cdn.server_close)
        self.addCleanup(thread.join)
        self.addCleanup(self.cdn.shutdown)
        self.url = f"http://127.0.0.1:{self.cdn.server_port}/"

        # Retries wait for seconds, and a proxy would hide the local server.
        self.sleep = self.enter(mock.patch("merge_cdn_metadata.time.sleep"))
        self.enter(mock.patch.dict("os.environ", {"no_proxy": "127.0.0.1"}))

    def enter(self, patcher):
        self.addCleanup(patcher.stop)
        return patcher.start()

    def write_local(self, name, *versions, checksums=merge_cdn_metadata.CHECKSUMS):
        path = self.repo / name
        path.parent.mkdir(parents=True)
        path.write_bytes(metadata(*versions))
        for extension in checksums:
            digest = hashlib.new(extension, path.read_bytes()).hexdigest()
            path.with_name(f"{path.name}.{extension}").write_text(digest)
        return path

    def serve(self, name, *replies):
        self.cdn.replies[f"/{name}"] = list(replies)

    def run_script(self):
        argv = ["merge_cdn_metadata.py", str(self.repo), self.url]
        with mock.patch("sys.argv", argv), contextlib.redirect_stdout(io.StringIO()):
            merge_cdn_metadata.main()

    def files(self):
        return {p: p.read_bytes() for p in self.repo.rglob("*") if p.is_file()}

    def assert_versions(self, path, *expected):
        found = [v.text for v in ET.parse(path).findall("./versioning/versions/version")]
        self.assertEqual(list(expected), found)

    def assert_checksums_match(self, path):
        for extension in ("md5", "sha1", "sha256", "sha512"):
            with self.subTest(extension=extension):
                expected = hashlib.new(extension, path.read_bytes()).hexdigest()
                self.assertEqual(expected, path.with_name(f"{path.name}.{extension}").read_text())

    def test_keeps_old_versions_and_adds_the_new_one_last(self):
        path = self.write_local(CORE, "2027.1.0")
        self.serve(CORE, (200, metadata("2027.0.0-alpha1", "2027.0.0-alpha2")))

        self.run_script()

        self.assert_versions(path, "2027.0.0-alpha1", "2027.0.0-alpha2", "2027.1.0")
        self.assertEqual("2027.1.0", ET.parse(path).findtext("./versioning/latest"))
        self.assertEqual("2027.1.0", ET.parse(path).findtext("./versioning/release"))

    def test_does_not_list_a_republished_version_twice(self):
        path = self.write_local(CORE, "2027.1.0")
        self.serve(CORE, (200, metadata("2027.0.0", "2027.1.0")))

        self.run_script()

        self.assert_versions(path, "2027.0.0", "2027.1.0")

    def test_merges_each_artifact_with_its_own_history(self):
        core = self.write_local(CORE, "2027.1.0")
        commands3 = self.write_local(COMMANDS3, "2027.1.0")
        self.serve(CORE, (200, metadata("2027.0.0")))
        self.serve(COMMANDS3, (200, metadata("2027.0.5")))

        self.run_script()

        self.assert_versions(core, "2027.0.0", "2027.1.0")
        self.assert_versions(commands3, "2027.0.5", "2027.1.0")

    def test_sends_its_own_user_agent(self):
        self.write_local(CORE, "2027.1.0")

        self.run_script()

        self.assertEqual([(f"/{CORE}", "yass-release-ci")], self.cdn.requests)

    def test_rewrites_all_checksums(self):
        path = self.write_local(CORE, "2027.1.0")
        before = path.read_bytes()
        self.serve(CORE, (200, metadata("2027.0.0")))

        self.run_script()

        self.assertNotEqual(before, path.read_bytes())
        self.assert_checksums_match(path)

    def test_does_not_create_checksums_gradle_did_not_write(self):
        path = self.write_local(CORE, "2027.1.0", checksums=["sha1"])
        self.serve(CORE, (200, metadata("2027.0.0")))

        self.run_script()

        self.assertEqual({path, path.with_name(f"{path.name}.sha1")}, set(self.files()))

    def test_404_keeps_the_local_files(self):
        self.write_local(CORE, "2027.1.0")
        before = self.files()

        self.run_script()

        self.assertEqual(before, self.files())
        self.assertEqual(1, len(self.cdn.requests))

    def test_other_http_errors_abort_and_change_nothing(self):
        self.write_local(CORE, "2027.1.0")
        before = self.files()
        for status in (403, 500, 503):
            with self.subTest(status=status):
                self.cdn.requests.clear()
                self.serve(CORE, (status, b""))

                with self.assertRaises(urllib.error.HTTPError) as raised:
                    self.run_script()

                raised.exception.close()
                self.assertEqual(status, raised.exception.code)
                self.assertEqual(4, len(self.cdn.requests))
                self.assertEqual(before, self.files())

    def test_unreachable_cdn_aborts_and_changes_nothing(self):
        self.write_local(CORE, "2027.1.0")
        before = self.files()
        refused = urllib.error.URLError(ConnectionRefusedError())

        with mock.patch("urllib.request.urlopen", side_effect=refused) as urlopen:
            with self.assertRaises(urllib.error.URLError):
                self.run_script()

        self.assertEqual(4, urlopen.call_count)
        self.assertEqual(before, self.files())

    def test_reply_that_is_not_xml_aborts_and_changes_nothing(self):
        self.write_local(CORE, "2027.1.0")
        before = self.files()
        self.serve(CORE, (200, b"Down for maintenance"))

        with self.assertRaises(ET.ParseError):
            self.run_script()

        self.assertEqual(before, self.files())

    def test_retries_after_a_temporary_error(self):
        path = self.write_local(CORE, "2027.1.0")
        self.serve(CORE, (503, b""), (200, metadata("2027.0.0")))

        self.run_script()

        self.assert_versions(path, "2027.0.0", "2027.1.0")
        self.assertEqual(1, self.sleep.call_count)

    def test_repo_without_metadata_aborts(self):
        with self.assertRaisesRegex(SystemExit, "No maven-metadata.xml"):
            self.run_script()


if __name__ == "__main__":
    unittest.main()
