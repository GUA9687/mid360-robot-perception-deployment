from pathlib import Path
import subprocess
import sys
import unittest


SCRIPT = Path(__file__).with_name("paramiko_interactive_login.py")


class LoginHelperTests(unittest.TestCase):
    def test_fingerprint_cli_formats_sha256_without_padding(self):
        """Catches padded or non-OpenSSH SHA256 fingerprint formatting."""
        completed = subprocess.run(
            [sys.executable, str(SCRIPT), "--fingerprint-hex", "616263"],
            capture_output=True,
            text=True,
            check=False,
        )

        self.assertEqual(completed.returncode, 0)
        self.assertEqual(
            completed.stdout.strip(),
            "SHA256:ungWv48Bz+pBQUDeXa4iI7ADYaOWF3qctBD/YfIAFa0",
        )

    def test_verify_cli_accepts_matching_fingerprint(self):
        """Catches rejecting the independently verified host key."""
        completed = subprocess.run(
            [
                sys.executable,
                str(SCRIPT),
                "--verify-key-hex",
                "616263",
                "--expected",
                "SHA256:ungWv48Bz+pBQUDeXa4iI7ADYaOWF3qctBD/YfIAFa0",
            ],
            capture_output=True,
            text=True,
            check=False,
        )

        self.assertEqual(completed.returncode, 0)
        self.assertEqual(completed.stdout.strip(), "host-key-ok")

    def test_verify_cli_rejects_mismatched_fingerprint(self):
        """Catches allowing a different SSH host key to receive the password."""
        completed = subprocess.run(
            [
                sys.executable,
                str(SCRIPT),
                "--verify-key-hex",
                "616263",
                "--expected",
                "SHA256:wrong",
            ],
            capture_output=True,
            text=True,
            check=False,
        )

        self.assertEqual(completed.returncode, 3)
        self.assertIn("host-key-mismatch", completed.stderr)


if __name__ == "__main__":
    unittest.main()
