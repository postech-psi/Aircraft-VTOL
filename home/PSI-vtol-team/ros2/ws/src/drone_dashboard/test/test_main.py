from drone_dashboard.main import _chromium_flags


def test_wsl_chromium_flags_keep_webgl_and_disable_gpu_compositing():
    flags = _chromium_flags("--custom-flag", is_wsl=True, is_root=False).split()

    assert "--custom-flag" in flags
    assert "--enable-webgl" in flags
    assert "--use-angle=swiftshader" in flags
    assert "--disable-gpu-compositing" in flags
    assert "--disable-gpu" not in flags


def test_native_linux_does_not_force_wsl_software_compositing():
    flags = _chromium_flags("", is_wsl=False, is_root=False).split()

    assert "--enable-webgl" in flags
    assert "--disable-gpu-compositing" not in flags
