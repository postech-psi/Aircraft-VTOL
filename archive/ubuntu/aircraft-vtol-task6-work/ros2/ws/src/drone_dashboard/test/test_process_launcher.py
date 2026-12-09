import os

from drone_dashboard.launcher.process_launcher import ProcessLauncherPool


def test_linux_commands_start_in_their_own_process_group():
    shell, arguments = ProcessLauncherPool._shell_command("echo ready")

    if os.name == "nt":
        assert shell == "cmd.exe"
    else:
        assert shell.endswith("setsid")
        assert arguments == ["/bin/bash", "-lc", "echo ready"]
