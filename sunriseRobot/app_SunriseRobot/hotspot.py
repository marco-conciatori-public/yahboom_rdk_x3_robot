"""
Wi-Fi hotspot on wlan0, run by NetworkManager.

NetworkManager already manages wlan0 (it connects to the known Wi-Fi networks), so the hotspot is just another
NetworkManager connection profile: access point mode, with ipv4.method=shared, which makes NetworkManager run
its own dnsmasq as DHCP server for the clients. Bringing the profile up replaces the Wi-Fi connection; bringing
it down lets NetworkManager reconnect to a known network on its own.

The profile is (re)written from the given settings before every activation, so a change in robot_head.yaml
applies at the next activation, with nothing to install by hand. It never autoconnects: the robot boots on Wi-Fi.
"""
import subprocess

PROFILE_NAME = 'robot_hotspot'
INTERFACE = 'wlan0'
# activating can take a while: wlan0 leaves the current network, switches to AP mode, starts dnsmasq
NMCLI_TIMEOUT = 60  # seconds


def _nmcli(*arguments: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        ['nmcli', *arguments],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
        timeout=NMCLI_TIMEOUT,
    )


def _profile_exists() -> bool:
    return _nmcli('connection', 'show', PROFILE_NAME).returncode == 0


def is_active() -> bool:
    # True if the hotspot profile is currently up. False also when nmcli is missing (off-robot).
    try:
        result = _nmcli('-t', '-f', 'NAME', 'connection', 'show', '--active')
    except (OSError, subprocess.TimeoutExpired):
        return False
    return PROFILE_NAME in result.stdout.splitlines()


def write_profile(ssid: str, password: str, ip: str, channel: int) -> None:
    settings = [
        'connection.autoconnect', 'no',
        '802-11-wireless.ssid', ssid,
        '802-11-wireless.mode', 'ap',
        '802-11-wireless.band', 'bg',  # 2.4 GHz: every phone and the Quest can join it
        '802-11-wireless.channel', str(channel),
        '802-11-wireless-security.key-mgmt', 'wpa-psk',
        '802-11-wireless-security.proto', 'rsn',
        '802-11-wireless-security.pairwise', 'ccmp',
        '802-11-wireless-security.group', 'ccmp',
        '802-11-wireless-security.psk', password,
        'ipv4.method', 'shared',
        'ipv4.addresses', f'{ip}/24',
        'ipv6.method', 'ignore',
    ]
    if _profile_exists():
        command = ['connection', 'modify', PROFILE_NAME, *settings]
    else:
        command = ['connection', 'add', 'type', 'wifi', 'ifname', INTERFACE, 'con-name', PROFILE_NAME, *settings]
    result = _nmcli(*command)
    if result.returncode != 0:
        raise RuntimeError(f'nmcli could not write the hotspot profile: {result.stderr.strip()}')


def activate(ssid: str, password: str, ip: str, channel: int) -> None:
    write_profile(ssid=ssid, password=password, ip=ip, channel=channel)
    result = _nmcli('connection', 'up', PROFILE_NAME)
    if result.returncode != 0:
        raise RuntimeError(f'nmcli could not start the hotspot: {result.stderr.strip()}')


def deactivate() -> None:
    result = _nmcli('connection', 'down', PROFILE_NAME)
    if result.returncode != 0:
        raise RuntimeError(f'nmcli could not stop the hotspot: {result.stderr.strip()}')
