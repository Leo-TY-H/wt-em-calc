"""Which compiled missiles the launch model can start.

The input compiler publishes every air-to-air missile whose flight properties
load. Whether the launcher model has a path for a missile's guidance (lock
before or after launch, inertial navigation, a second seeker head, ...) is a
separate question, answered only by the model's own launcher setup. This module
asks that setup, with the same calls a launch makes before its first step, so
the catalog offers a missile only when a launch can start. The rule stays in
the model: nothing here names a missile or repeats a guidance condition.
"""
from pathlib import Path
import sys

MODEL = Path(__file__).with_name('missile_model')
if str(MODEL) not in sys.path:
    # Appended, not inserted: the model's flat module names must never shadow
    # a service module. No name is shared between the two folders.
    sys.path.append(str(MODEL))

NOT_MODELLED = 'This missile uses guidance that is not modelled yet.'
LEVEL = [0., 0., 0., 1.]
# A level launcher; as in a launch, nothing is read from the profile's own saved release record.
RECORD = dict(position=[0., 5000., 0.], velocity=[300., 0., 0.], quaternion=LEVEL, omega=[0., 0., 0.], time=0.)


def refusal(profile):
    """Why the launch model cannot start this profile, or None when it can.

    Runs the target-independent part of the website launch: launcher properties
    and the seeker reset at a level launcher. NotImplementedError is the model
    declining a guidance path it does not cover; any other failure of the same
    setup would fail every launch of this missile too, and is reported as such.
    """
    from body_launch import construct
    from missile_initialization import optical_reset, radar_reset
    from missile_support import profile_with_support
    try:
        properties = profile['properties']
        if profile['family'] == 'optical':
            optical_reset(properties['rocket'], properties['guidance'], LEVEL)
        elif profile['family'] == 'radar':
            # Only the properties are validated; the saved state is not copied.
            profile_with_support(dict(asset=profile['asset'], properties=properties))
            radar_reset(profile['asset'], profile['release_inputs']['constructed_guidance'], construct(RECORD))
        else:
            return dict(kind='not_modelled', detail=f"No launch model for {profile['family']!r} guidance")
    except NotImplementedError as error:
        return dict(kind='not_modelled', detail=str(error))
    except Exception as error:
        return dict(kind='setup_failed', detail=f'{type(error).__name__}: {error}')
    return None


def without_lock(profile):
    """Whether the launcher may release this missile before its seeker has locked.

    The launcher's own lock mode decides, as in a launch with the request's
    launch_without_lock set; a profile the setup refuses answers False.
    """
    from optical_prelaunch import properties
    if profile['family'] != 'optical':
        return False
    try:
        return properties(profile['properties']['rocket'], profile['properties']['guidance'])['lock_mode'] > 0
    except Exception:
        return False


def public_error(error):
    """A launch error as the page should show it.

    The engine reports a model refusal reached during flight as the model's
    own NotImplementedError text; the page gets the plain statement instead.
    """
    return NOT_MODELLED if str(error).startswith('NotImplementedError') else error
