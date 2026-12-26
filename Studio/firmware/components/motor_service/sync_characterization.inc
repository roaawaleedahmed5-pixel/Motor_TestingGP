/* Read-only snapshot of synchronized trajectory feedback.
 * Does not renew the host lease or perform CAN transactions.
 */
bool motor_service_sync_trace(unsigned index, MotorSyncTrace *out)
{
    if (!out || !sync_run.active ||
        sync_run.state != MODE_RUNNING ||
        sync_run.arming || index >= sync_run.count)
        return false;

    const StudioSyncAxis *a = &sync_run.stream.axes[index];

    if (!a->feedback_us)
        return false;

    *out = (MotorSyncTrace){
        .node = a->node,
        .timestamp_us = a->feedback_us,
        .target = a->feedback_target,
        .actual = a->actual_position
    };

    return true;
}
