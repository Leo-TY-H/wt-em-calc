"""Compose the optical flight guidance with aircraft support and inertial history.

Loaded properties, provider callbacks, designation records and point targets
are explicit inputs. No aircraft data or seeker lock is inferred from the body
alone. The complete seeker and inertial histories remain in state.
"""
from flight_inertial import project, update as inertial_update
from optical_manager import update as manager_update
from optical_point_controls import update as controls_update


def update(p,state,old,new,elapsed,clocks,targets,context,*,suppress=False,context_value=0.,height_query=None,
           observation_step=None,matrix_velocity_frame=True):
    """One manager update with the recovered inertial helpers connected.

    p adds the explicit loaded ``inertial`` properties to the optical control
    properties; ``manager`` must contain the provider manager's expanded fields.
    context supplies ``provider`` (or None), ``records``, ``channel_counts`` and
    ``lag_limit``. Optional ``noise_tables`` supplies initialized drift tables;
    otherwise the recovered fixed-seed startup tables apply.
    """
    inertial=p['inertial'];lag=context['lag_limit']

    def estimate(args):
        return inertial_update(inertial,**args,lag_limit=lag,noise_tables=context.get('noise_tables'))

    def manager(properties,history,old_body,new_body,age,services,**kwargs):
        services=dict(services,project=lambda args:project(**args),inertial_update=estimate)
        return manager_update(properties,history,old_body,new_body,age,services,provider=context['provider'],
            records=context['records'],channel_counts=context['channel_counts'],
            seeker_rate=state['seeker']['state']['angular_rate'],**kwargs)

    if observation_step is None:
        return controls_update(p,state,old,new,elapsed,clocks,targets,suppress=suppress,context_value=context_value,
            height_query=height_query,matrix_velocity_frame=matrix_velocity_frame,manager_step=manager)
    return controls_update(p,state,old,new,elapsed,clocks,targets,suppress=suppress,context_value=context_value,
        height_query=height_query,observation_step=observation_step,matrix_velocity_frame=matrix_velocity_frame,
        manager_step=manager)
