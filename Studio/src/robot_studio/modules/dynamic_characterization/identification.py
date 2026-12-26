"""Descriptive closed-loop identification; not a plant stability certificate."""
import numpy as np


def identify_baseline(samples, nodes):
    report = {}
    for node in nodes:
        rows = [r for r in samples if r["node"] == node]
        result = {"samples": len(rows), "model": None, "qualified_for_gain_prediction": False}
        report[str(node)] = result
        if len(rows) < 20:
            result["reason"] = "insufficient_samples"
            continue
        t = np.asarray([r["timestamp_us"] for r in rows], dtype=float) / 1e6
        u = np.asarray([r["target_counts"] for r in rows], dtype=float)
        y = np.asarray([r["actual_counts"] for r in rows], dtype=float)
        dt = float(np.median(np.diff(t)))
        if dt <= 0 or np.ptp(u) == 0:
            result["reason"] = "unexcited_or_invalid_timebase"
            continue
        # Use only consecutive, approximately uniform samples; never bridge trace gaps.
        valid = (np.abs(np.diff(t)[:-1]-dt) <= .1*dt) & (np.abs(np.diff(t)[1:]-dt) <= .1*dt)
        scale = float(np.ptp(u)); u = (u-u[0])/scale; y = (y-y[0])/scale
        X = np.column_stack((y[1:-1], y[:-2], u[1:-1], u[:-2], np.ones(len(y)-2)))[valid]
        z = y[2:][valid]
        split = int(.7*len(z))
        if split < 10 or len(z)-split < 5 or np.linalg.matrix_rank(X[:split]) < 5:
            result["reason"] = "insufficient_identifiable_data"
            continue
        coeff = np.linalg.lstsq(X[:split], z[:split], rcond=None)[0]
        poles = np.roots([1, -coeff[0], -coeff[1]])
        error = z[split:] - X[split:] @ coeff
        result.update(model="ARX(2,2)", sample_period_s=dt, coefficients=coeff.tolist(),
                      pole_magnitudes=np.abs(poles).tolist(), validation_rmse_counts=float(np.sqrt(np.mean(error**2))*scale),
                      reason="closed_loop_model_does_not_identify_internal_gain_sensitivity")
    return report
