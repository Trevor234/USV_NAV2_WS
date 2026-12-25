"""Safety contracts shared by real-boat launch entry points."""

from pathlib import Path

import yaml


def validate_real_orin_contracts(
    vehicle,
    mavros_config,
    *,
    output_mode,
    thrust_input_mode,
    controller_id,
):
    """Enforce the MAVROS, PWM, and MPPI command-chain contracts."""
    denylist = mavros_config['/mavros']['ros__parameters']['plugin_denylist']
    contract = vehicle['mavros_contract']
    if denylist != contract['plugin_denylist'] or 'sys_time' not in denylist:
        raise ValueError('MAVROS must deny sys_time on the /mavros UAS node')

    pwm_contract = (
        contract['rc_pwm_min'], contract['rc_pwm_center'], contract['rc_pwm_max'],
    )
    thruster = vehicle['thruster']
    rc_override = vehicle['rc_override']
    if pwm_contract != (1000, 1500, 2000):
        raise ValueError('MAVROS RC PWM contract must be 1000/1500/2000 us')
    if (thruster['pwm_min'], thruster['pwm_center'], thruster['pwm_max']) != pwm_contract:
        raise ValueError('thruster PWM range must match mavros_contract (1000/1500/2000 us)')
    if (
        rc_override['rc_pwm_min'], rc_override['rc_pwm_center'], rc_override['rc_pwm_max']
    ) != pwm_contract:
        raise ValueError('rc_override PWM range must match mavros_contract (1000/1500/2000 us)')

    if output_mode == 'mavros_rc_thrust' and thrust_input_mode == 'mppi_thrust':
        if controller_id not in ('FollowPath', 'nmpc_controller'):
            raise ValueError(
                'mppi_thrust requires controller_id:=FollowPath or nmpc_controller'
            )


def load_ntrip_parameters(ntrip_params_file, ntrip_version):
    """Resolve NTRIP parameter files while allowing protocol version overrides."""
    overrides = {}
    if ntrip_version:
        overrides['ntrip_version'] = int(ntrip_version)
    if not ntrip_params_file:
        return [overrides] if overrides else []
    path = Path(ntrip_params_file).expanduser()
    if not path.is_file():
        raise ValueError(f'ntrip_params_file does not exist: {path}')
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError(f'ntrip_params_file must contain a YAML mapping: {path}')
    if 'ntrip_rtcm_node' in raw or '/**' in raw:
        return [str(path), overrides] if overrides else [str(path)]
    if isinstance(raw.get('ntrip'), dict):
        params = dict(raw['ntrip'])
        params.update(overrides)
        return [params]
    raise ValueError(
        f'ntrip_params_file must define ntrip_rtcm_node.ros__parameters or ntrip mapping: {path}'
    )
