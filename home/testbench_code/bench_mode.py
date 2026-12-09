"""같은 Jetson을 ROS 작업에서 테스트벤치 작업으로 전환합니다.

기본 실행: sudo .venv/bin/python bench_mode.py
측정까지 실행: sudo .venv/bin/python bench_mode.py --run

사용자의 기존 Docker 컨테이너 microxrce-agent만 중지합니다. 컨테이너의
이미지/환경 변수/921600 baud 명령/자동 실행 정책은 Docker에 그대로 둡니다.
main.py 실행은 --run을 지정했을 때만 하며, 원래의 측정 확인 절차를 거칩니다.
ROS 복귀는 같은 폴더의 ros_mode.py가 담당하며 이 파일의 공통 함수를 사용합니다.
"""

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time

from settings import load_config, validate

ROOT = Path(__file__).resolve().parent
CONTAINER = "microxrce-agent"
STATE_DIR = Path("/var/lib/motor-testbench-mode")


class SwitchError(RuntimeError):
    """전환을 완료하지 못했음을 알립니다. 임의의 프로세스를 강제 종료하지 않습니다."""


def require_jetson():
    """실제 전환은 Linux 관리자 권한으로만 실행합니다."""
    if not sys.platform.startswith("linux"):
        raise SwitchError("이 파일은 Jetson 터미널에서 실행하세요.")
    if os.geteuid() != 0:
        raise SwitchError("앞에 sudo를 붙여 실행하세요.")
    if shutil.which("docker") is None:
        raise SwitchError("기존 Docker 명령을 찾을 수 없습니다.")


class StateStore:
    """복귀할 컨테이너 ID를 원자적으로 저장하고 두 전환의 동시 실행을 막습니다.

    상태는 프로젝트 폴더 밖에 둡니다. 관리자 소유의 비공개 폴더/파일만 쓰고
    심볼릭 링크를 따라가지 않습니다. 컨테이너 환경 변수나 비밀번호는 저장하지 않습니다.
    """

    def __init__(self, directory=STATE_DIR):
        self.directory = Path(directory)
        self.path = self.directory / "state.json"

    @contextmanager
    def locked(self):
        import fcntl
        if self.directory.is_symlink():
            raise SwitchError("전환 기록 폴더가 심볼릭 링크입니다.")
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = self.directory.stat()
        if info.st_uid != os.geteuid() or info.st_mode & 0o077:
            raise SwitchError("전환 기록 폴더의 소유자/권한이 예상과 다릅니다.")
        fd = os.open(self.directory / "switch.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        try:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
                raise SwitchError("전환 잠금 파일의 소유자/권한이 예상과 다릅니다.")
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise SwitchError("다른 전환 또는 --run 측정이 진행 중입니다. 먼저 그 작업을 종료하세요.") from error
            yield
        finally:
            os.close(fd)

    def read(self):
        if not self.path.exists() and not self.path.is_symlink():
            return None
        fd = os.open(self.path, os.O_RDONLY | os.O_NOFOLLOW)
        with os.fdopen(fd, encoding="utf-8") as handle:
            info = os.fstat(handle.fileno())
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
                raise SwitchError("전환 기록 파일의 소유자/권한이 예상과 다릅니다.")
            state = json.load(handle)
        if (not isinstance(state, dict) or state.get("version") != 1 or
                re.fullmatch(r"[0-9a-f]{64}", str(state.get("container_id", ""))) is None or
                state.get("container_name") != CONTAINER or
                not isinstance(state.get("image_id"), str) or
                not isinstance(state.get("port"), str) or not state["port"].startswith("/dev/")):
            raise SwitchError("전환 기록 형식이 올바르지 않습니다. 파일을 임의로 수정하지 마세요.")
        return state

    def write(self, state):
        descriptor, name = tempfile.mkstemp(prefix=".state-", dir=self.directory)
        temporary = Path(name)
        try:
            with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
                json.dump(state, handle, ensure_ascii=False, indent=2)
                handle.flush()
                os.fsync(handle.fileno())
            temporary.replace(self.path)
        finally:
            temporary.unlink(missing_ok=True)


class LinuxDocker:
    """셸 문자열을 만들지 않고 지정한 Docker 컨테이너 하나만 조작합니다."""

    def docker(self, *arguments, timeout=30):
        try:
            result = subprocess.run(["docker", *arguments], check=True, capture_output=True,
                                    text=True, timeout=timeout)
        except subprocess.CalledProcessError as error:
            raise SwitchError("Docker 명령 실패: " + error.stderr.strip()) from error
        except subprocess.TimeoutExpired as error:
            raise SwitchError("Docker 응답 시간 초과. 전환 기록을 보존했습니다. 현재 컨테이너 상태를 확인하세요.") from error
        return result.stdout

    def inspect(self, reference):
        items = json.loads(self.docker("container", "inspect", reference))
        if len(items) != 1:
            raise SwitchError("대상 컨테이너를 하나로 확인할 수 없습니다.")
        return items[0]

    def stop(self, identifier):
        # restart=unless-stopped 설정은 그대로 유지합니다. 삭제/정책 변경을 하지 않습니다.
        self.docker("container", "stop", "-t", "10", identifier)

    def start(self, identifier):
        self.docker("container", "start", identifier)

    def require_port(self, port):
        if not isinstance(port, str) or not port.startswith("/dev/"):
            raise SwitchError("config.yaml의 pixhawk.port에 실제 /dev/serial/by-id/... 경로를 입력하세요.")
        try:
            info = Path(port).stat()
        except FileNotFoundError as error:
            raise SwitchError(f"USB-TTL 장치가 없습니다: {port}") from error
        if not stat.S_ISCHR(info.st_mode):
            raise SwitchError("port가 시리얼 장치 파일이 아닙니다.")

    def owners(self, port):
        # fuser 설치에 의존하지 않고 열린 fd의 장치 번호로 점유자를 찾습니다.
        # /dev/ttyUSB0과 /dev/serial/by-id/... 별칭도 같은 장치로 판별합니다.
        self.require_port(port)
        device = Path(port).stat().st_rdev
        result = set()
        for process in Path("/proc").iterdir():
            if not process.name.isdigit():
                continue
            try:
                for descriptor in (process / "fd").iterdir():
                    try:
                        info = descriptor.stat()
                        if stat.S_ISCHR(info.st_mode) and info.st_rdev == device:
                            result.add(int(process.name))
                            break
                    except (FileNotFoundError, ProcessLookupError):
                        continue
            except (FileNotFoundError, ProcessLookupError):
                continue
            except PermissionError as error:
                raise SwitchError("포트 점유자를 확인할 권한이 없습니다. Jetson 호스트에서 sudo로 실행하세요.") from error
        return result

    def is_agent(self, pid):
        try:
            command = (Path("/proc") / str(pid) / "cmdline").read_bytes().split(b"\0")[0]
        except (FileNotFoundError, ProcessLookupError):
            return False
        return Path(os.fsdecode(command)).name == "MicroXRCEAgent"


def validate_container(info):
    """사용자가 확인한 Agent 컨테이너인지 확인합니다. --rm 컨테이너는 중지하지 않습니다."""
    if (info.get("Name", "").lstrip("/") != CONTAINER or
            re.fullmatch(r"[0-9a-f]{64}", info.get("Id", "")) is None):
        raise SwitchError("기존 microxrce-agent 컨테이너가 아닙니다.")
    command = " ".join([info.get("Path", ""), *info.get("Args", [])])
    if not re.search(r"\bMicroXRCEAgent\b", command):
        raise SwitchError("이 컨테이너의 실행 명령에서 MicroXRCEAgent를 확인하지 못했습니다.")
    if info.get("HostConfig", {}).get("AutoRemove") is not False:
        raise SwitchError("정지 시 자동 삭제(--rm)되는 컨테이너입니다. 복귀할 수 없어 전환하지 않았습니다.")
    if any(info.get("State", {}).get(key) for key in ("Paused", "Restarting", "Dead")):
        raise SwitchError("컨테이너가 일시정지/재시작/오류 상태입니다. 먼저 Docker 상태를 확인하세요.")


class ModeSwitcher:
    """정지 전 복귀 대상을 기록하고, 포트 점유가 예상과 다르면 전환을 중단합니다."""

    def __init__(self, host, store, wait_s=8):
        self.host, self.store, self.wait_s = host, store, wait_s

    @staticmethod
    def snapshot(info, port):
        return {"version": 1, "container_id": info["Id"], "container_name": CONTAINER,
                "image_id": info["Image"], "port": port,
                "was_running": bool(info["State"]["Running"]),
                "saved_at": datetime.now(timezone.utc).isoformat()}

    def assert_owners(self, port, info, allow_initializing=False):
        owners = self.host.owners(port)
        pid = int(info["State"].get("Pid", 0))
        expected = {pid} if info["State"]["Running"] and self.host.is_agent(pid) else set()
        if owners - expected:
            raise SwitchError(f"다른 프로그램이 포트를 사용 중입니다(PID {sorted(owners - expected)}). 먼저 그 작업을 정상 종료하세요.")
        if info["State"]["Running"] and not expected:
            if allow_initializing and not owners:
                return owners  # Docker 시작 직후 bash가 Agent로 바뀌는 짧은 구간입니다.
            raise SwitchError("실행 중인 컨테이너의 주 프로세스가 MicroXRCEAgent인지 확인할 수 없습니다.")
        return owners

    def bench(self, port):
        self.host.require_port(port)
        info = self.host.inspect(CONTAINER)
        validate_container(info)
        old = self.store.read()
        if old and old.get("phase") != "ros" and old["container_id"] != info["Id"]:
            raise SwitchError("기존 복귀 기록과 현재 컨테이너 ID가 다릅니다. 기록을 덮어쓰지 않았습니다.")
        self.assert_owners(port, info)
        state = self.snapshot(info, port)
        state["phase"] = "switching_to_bench"
        self.store.write(state)  # 이 저장이 실패하면 컨테이너를 중지하지 않습니다.
        if info["State"]["Running"]:
            self.host.stop(info["Id"])
        # stop이 반환된 뒤에도 같은 컨테이너가 정지했고 포트가 비었는지 확인합니다.
        current = self.host.inspect(info["Id"])
        if current["State"]["Running"] or self.host.owners(port):
            raise SwitchError("포트가 해제되지 않았습니다. 측정은 시작하지 않았고 복귀 기록은 보존했습니다.")
        state["phase"] = "bench"
        self.store.write(state)
        return state

    def ros(self, fallback_port):
        state = self.store.read()
        info = self.host.inspect(state["container_id"] if state else CONTAINER)
        validate_container(info)
        if state and (info["Id"] != state["container_id"] or info["Image"] != state["image_id"]):
            raise SwitchError("복귀 대상 컨테이너/이미지가 바뀌었습니다. 다른 대상을 자동 시작하지 않습니다.")
        if state is None:
            state = self.snapshot(info, fallback_port)
        port = state["port"]
        self.host.require_port(port)
        self.assert_owners(port, info, allow_initializing=True)
        state["phase"] = "switching_to_ros"
        self.store.write(state)
        if not info["State"]["Running"]:
            self.host.start(info["Id"])
        deadline = time.monotonic() + self.wait_s
        while True:
            current = self.host.inspect(info["Id"])
            validate_container(current)
            owners = self.assert_owners(port, current, allow_initializing=True)
            if current["State"]["Running"] and owners:
                state["phase"] = "ros"
                self.store.write(state)
                return state
            if time.monotonic() >= deadline:
                raise SwitchError("Agent의 포트 사용을 확인하지 못했습니다. 컨테이너 로그를 확인하세요. 복귀 기록은 보존했습니다.")
            time.sleep(0.2)


def configured_port(config):
    port = config["pixhawk"].get("port")
    if not isinstance(port, str) or not port.strip():
        raise SwitchError("config.yaml의 pixhawk.port를 먼저 입력하세요.")
    return port


def run_measurement(config_path):
    """같은 터미널에서 원래 CLI를 실행하며 전환 잠금을 측정 종료까지 유지합니다."""
    child = subprocess.Popen([sys.executable, str(ROOT / "main.py"), "--config", str(config_path)], cwd=ROOT)
    while True:
        try:
            return child.wait()
        except KeyboardInterrupt:
            # 같은 foreground 그룹의 main.py도 Ctrl+C를 받습니다. 강제 kill 대신
            # 기존 main.py의 모터 정지/저장/자원 정리가 끝날 때까지 기다립니다.
            print("측정 프로그램의 정지 처리를 기다립니다.", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="ROS Agent 컨테이너를 잠시 멈추고 벤치용 포트를 준비")
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    parser.add_argument("--run", action="store_true", help="전환 후 기존 main.py까지 실행")
    args = parser.parse_args(argv)
    try:
        require_jetson()
        config = load_config(args.config)
        port = configured_port(config)
        if args.run:
            validate(config)  # 측정 설정이 미완성이면 ROS를 중지하기 전에 알려 줍니다.
        store = StateStore()
        with store.locked():
            state = ModeSwitcher(LinuxDocker(), store).bench(port)
            print(f"벤치 전환 완료: {CONTAINER} 정지, {state['port']} 사용 가능", flush=True)
            if args.run:
                return run_measurement(args.config.resolve())
            print("모터 측정은 시작하지 않았습니다. 측정까지 하려면 같은 명령에 --run을 붙이세요.")
        return 0
    except KeyboardInterrupt:
        print("전환을 중단했습니다. ros_mode.py로 컨테이너 상태를 확인하며 복귀할 수 있습니다.", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"벤치 전환 실패: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
