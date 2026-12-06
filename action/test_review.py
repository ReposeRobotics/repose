#!/usr/bin/env python3
"""Tests for action/review.py. Run: python3 -m unittest discover -s action"""

import os
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import review


class RunCommandTest(unittest.TestCase):
    def test_run_uses_argv_and_shell_false(self):
        with mock.patch.object(review.subprocess, "run") as mock_run:
            mock_run.return_value = subprocess.CompletedProcess(
                args=["git", "status"], returncode=0, stdout="ok\n", stderr=""
            )
            out = review.run(["git", "status"])
        self.assertEqual(out, "ok")
        mock_run.assert_called_once_with(
            ["git", "status"], capture_output=True, text=True, shell=False
        )

    def test_run_handles_missing_binary_and_nonzero(self):
        with mock.patch.object(
            review.subprocess, "run", side_effect=FileNotFoundError("no gh")
        ):
            self.assertEqual(review.run(["gh", "pr", "view"]), "")

        with mock.patch.object(review.subprocess, "run") as mock_run:
            mock_run.return_value = subprocess.CompletedProcess(
                args=["git", "fetch"], returncode=128, stdout="err", stderr="fatal"
            )
            self.assertEqual(review.run(["git", "fetch"]), "")

    def test_get_diff_with_untrusted_base_ref_does_not_use_shell(self):
        payload = "main; touch /tmp/pwned && $(id)"
        calls = []

        def fake_run(argv, **kwargs):
            calls.append((argv, kwargs))
            return subprocess.CompletedProcess(
                args=argv, returncode=0, stdout="diff --git a/x b/x\n", stderr=""
            )

        with (
            mock.patch.dict(os.environ, {"GITHUB_BASE_REF": payload}, clear=False),
            mock.patch.object(review.subprocess, "run", side_effect=fake_run),
        ):
            diff = review.get_diff()

        self.assertIn("diff --git", diff)
        self.assertEqual(len(calls), 2)
        for argv, kwargs in calls:
            self.assertIsInstance(argv, list)
            self.assertIs(kwargs.get("shell"), False)
        self.assertEqual(
            calls[0][0], ["git", "fetch", "--depth=50", "origin", "--", payload]
        )
        self.assertEqual(calls[1][0][:4], ["git", "diff", f"origin/{payload}...HEAD", "--"])


class DiffExclusionIntegrationTest(unittest.TestCase):
    def _git(self, cwd, *args):
        return subprocess.run(
            ["git", "-C", cwd, *args],
            check=True,
            capture_output=True,
            text=True,
        ).stdout

    def _write(self, root, rel, content):
        path = os.path.join(root, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(content)

    def test_excludes_cargo_lock_and_binary_fixtures_head_diff(self):
        with tempfile.TemporaryDirectory() as tmp:
            self._git(tmp, "init")
            self._git(tmp, "config", "user.email", "ci@example.com")
            self._git(tmp, "config", "user.name", "CI")

            self._write(tmp, "src/lib.rs", "pub fn a() -> i32 { 1 }\n")
            self._write(tmp, "Cargo.lock", "v1\n")
            self._write(tmp, "fuzz/Cargo.lock", "v1\n")
            self._write(tmp, "models/net.onnx", "onnx1\n")
            self._write(tmp, "logs/run.copper", "cop1\n")
            self._write(tmp, "videos/demo.mp4", "mp4_1\n")
            self._write(tmp, "assets/img.png", "png1\n")
            self._git(tmp, "add", ".")
            self._git(tmp, "commit", "-m", "initial")

            self._write(tmp, "src/lib.rs", "pub fn a() -> i32 { 2 }\n")
            self._write(tmp, "Cargo.lock", "v2\n")
            self._write(tmp, "fuzz/Cargo.lock", "v2\n")
            self._write(tmp, "models/net.onnx", "onnx2\n")
            self._write(tmp, "logs/run.copper", "cop2\n")
            self._write(tmp, "videos/demo.mp4", "mp4_2\n")
            self._write(tmp, "assets/img.png", "png2\n")
            self._git(tmp, "add", ".")
            self._git(tmp, "commit", "-m", "update")

            old_cwd = os.getcwd()
            try:
                os.chdir(tmp)
                with mock.patch.dict(os.environ, {"GITHUB_BASE_REF": ""}, clear=False):
                    diff = review.get_diff()
            finally:
                os.chdir(old_cwd)

            self.assertIn("src/lib.rs", diff)
            self.assertNotIn("Cargo.lock", diff)
            self.assertNotIn("net.onnx", diff)
            self.assertNotIn("run.copper", diff)
            self.assertNotIn("demo.mp4", diff)
            self.assertNotIn("img.png", diff)

    def test_excludes_cargo_lock_and_binary_fixtures_base_ref_diff(self):
        with tempfile.TemporaryDirectory() as tmp:
            bare = os.path.join(tmp, "bare.git")
            seed = os.path.join(tmp, "seed")
            clone = os.path.join(tmp, "clone")
            subprocess.run(["git", "init", "--bare", bare], check=True, capture_output=True)
            subprocess.run(["git", "clone", bare, seed], check=True, capture_output=True)
            self._git(seed, "config", "user.email", "ci@example.com")
            self._git(seed, "config", "user.name", "CI")
            self._write(seed, "src/lib.rs", "pub fn b() -> i32 { 1 }\n")
            self._write(seed, "Cargo.lock", "lock1\n")
            self._git(seed, "add", ".")
            self._git(seed, "commit", "-m", "base")
            self._git(seed, "push", "-u", "origin", "HEAD:v0.10.1")

            subprocess.run(["git", "clone", bare, clone], check=True, capture_output=True)
            self._git(clone, "config", "user.email", "ci@example.com")
            self._git(clone, "config", "user.name", "CI")
            self._git(clone, "checkout", "-b", "pr-branch", "origin/v0.10.1")
            self._write(clone, "src/lib.rs", "pub fn b() -> i32 { 42 }\n")
            self._write(clone, "Cargo.lock", "lock2\n")
            self._write(clone, "assets/model.onnx", "onnx\n")
            self._git(clone, "add", ".")
            self._git(clone, "commit", "-m", "pr")

            old_cwd = os.getcwd()
            try:
                os.chdir(clone)
                with mock.patch.dict(
                    os.environ, {"GITHUB_BASE_REF": "v0.10.1"}, clear=False
                ):
                    diff = review.get_diff()
            finally:
                os.chdir(old_cwd)

            self.assertIn("src/lib.rs", diff)
            self.assertNotIn("Cargo.lock", diff)
            self.assertNotIn("model.onnx", diff)


class FallbackBehaviorTest(unittest.TestCase):
    def test_missing_or_empty_mistral_key_exits_zero(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "review.py")
        for env_patch in [{}, {"MISTRAL_API_KEY": ""}]:
            env = {k: v for k, v in os.environ.items() if k != "MISTRAL_API_KEY"}
            env.update(env_patch)
            proc = subprocess.run(
                [sys.executable, script],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stderr)
            self.assertIn("skipping AI review", proc.stdout)

    def test_main_skips_when_key_missing(self):
        env = {k: v for k, v in os.environ.items() if k != "MISTRAL_API_KEY"}
        with (
            mock.patch.dict(os.environ, env, clear=True),
            mock.patch.object(review, "mistral") as mock_mistral,
        ):
            rc = review.main()
        self.assertEqual(rc, 0)
        mock_mistral.assert_not_called()

    def test_main_skips_when_diff_empty(self):
        with (
            mock.patch.dict(
                os.environ,
                {"MISTRAL_API_KEY": "test-key", "PR_NUMBER": "12"},
                clear=False,
            ),
            mock.patch.object(review, "get_diff", return_value="   "),
            mock.patch.object(review, "mistral") as mock_mistral,
        ):
            rc = review.main()
        self.assertEqual(rc, 0)
        mock_mistral.assert_not_called()

    def test_main_fails_open_on_api_and_comment_errors(self):
        with (
            mock.patch.dict(
                os.environ,
                {
                    "MISTRAL_API_KEY": "test-key",
                    "GITHUB_TOKEN": "gh-token",
                    "GITHUB_REF": "refs/pull/99/merge",
                },
                clear=False,
            ),
            mock.patch.object(review, "FAIL_ON_ERROR", False),
            mock.patch.object(review, "run", return_value=""),
            mock.patch.object(review, "get_diff", return_value="diff --git a/x b/x"),
            mock.patch.object(review, "mistral", side_effect=RuntimeError("boom")),
            mock.patch.object(
                review, "post_or_update", side_effect=RuntimeError("403 Forbidden")
            ) as mock_post,
        ):
            os.environ.pop("PR_NUMBER", None)
            rc = review.main()

        self.assertEqual(rc, 0)
        mock_post.assert_called_once()
        self.assertEqual(mock_post.call_args[0][0], "99")

    def test_main_returns_nonzero_when_fail_on_error_true(self):
        with (
            mock.patch.dict(
                os.environ,
                {"MISTRAL_API_KEY": "test-key", "PR_NUMBER": "5"},
                clear=False,
            ),
            mock.patch.object(review, "FAIL_ON_ERROR", True),
            mock.patch.object(review, "get_diff", return_value="diff --git a/x b/x"),
            mock.patch.object(review, "mistral", side_effect=RuntimeError("boom")),
        ):
            rc = review.main()

        self.assertEqual(rc, 1)


if __name__ == "__main__":
    unittest.main()
