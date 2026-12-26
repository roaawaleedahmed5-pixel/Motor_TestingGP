"""Sequential Gaussian-process Bayesian optimization."""

from dataclasses import dataclass

import numpy as np
from scipy.stats import norm
from scipy.stats.qmc import Sobol
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import (
    ConstantKernel, Matern, WhiteKernel,
)


@dataclass(frozen=True)
class Observation:
    parameters: tuple
    cost: float


class BayesianOptimizer:
    def __init__(self, dimensions=3, seed=42):
        self.dimensions = dimensions
        self.seed = seed
        self.observations = []
        self.sampler = Sobol(
            d=dimensions,
            scramble=True,
            seed=seed,
        )
        self.model = None
        self.last_expected_improvement = None

    def observe(self, parameters, cost):
        x = np.asarray(parameters, dtype=float)

        if x.shape != (self.dimensions,):
            raise ValueError("Invalid parameter dimensions")

        if not np.all(np.isfinite(x)):
            raise ValueError("Invalid parameters")

        if np.any(x < 0) or np.any(x > 1):
            raise ValueError("Parameters must be normalized")

        if not np.isfinite(cost) or cost < 0:
            raise ValueError("Invalid objective cost")

        self.observations.append(
            Observation(tuple(x), float(cost))
        )

    @property
    def best(self):
        if not self.observations:
            return None
        return min(
            self.observations,
            key=lambda observation: observation.cost,
        )

    def fit(self):
        x = np.asarray([
            o.parameters for o in self.observations
        ])
        y = np.asarray([
            o.cost for o in self.observations
        ])

        kernel = (
            ConstantKernel(1.0, (1e-3, 1e3))
            * Matern(
                length_scale=np.ones(self.dimensions),
                length_scale_bounds=(1e-3, 1e2),
                nu=2.5,
            )
            + WhiteKernel(
                noise_level=1e-4,
                noise_level_bounds=(1e-8, 1e0),
            )
        )

        self.model = GaussianProcessRegressor(
            kernel=kernel,
            normalize_y=True,
            alpha=1e-8,
            n_restarts_optimizer=5,
            random_state=self.seed,
        )

        self.model.fit(x, y)

    def expected_improvement(self, candidates):
        if self.model is None:
            raise RuntimeError("Model has not been fitted")

        mean, std = self.model.predict(
            candidates, return_std=True
        )

        improvement = self.best.cost - mean

        z = np.divide(
            improvement,
            std,
            out=np.zeros_like(improvement),
            where=std > 0,
        )

        ei = (
            improvement * norm.cdf(z)
            + std * norm.pdf(z)
        )

        return np.where(
            std > 0,
            np.maximum(ei, 0),
            np.maximum(improvement, 0),
        )

    def propose(self, candidates):
        """Rank caller-supplied, admissible candidates."""

        candidates = np.asarray(candidates, dtype=float)

        if (
            candidates.ndim != 2
            or candidates.shape[1] != self.dimensions
            or not len(candidates)
            or not np.all(np.isfinite(candidates))
            or np.any(candidates < 0)
            or np.any(candidates > 1)
        ):
            raise ValueError("Invalid candidate pool")

        tested = {o.parameters for o in self.observations}

        candidates = np.asarray([
            x for x in candidates
            if tuple(x) not in tested
        ])

        if not len(candidates):
            raise RuntimeError("Candidate pool exhausted")

        if len(self.observations) < 4:
            point = self.sampler.random(1)[0]
            distance = np.linalg.norm(
                candidates - point, axis=1
            )
            return candidates[np.argmin(distance)]

        self.fit()

        ei = self.expected_improvement(candidates)

        index = int(np.argmax(ei))
        self.last_expected_improvement = float(ei[index])
        return candidates[index].copy()

    def checkpoint(self):
        return {
            "dimensions": self.dimensions,
            "seed": self.seed,
            "sampler_generated": int(self.sampler.num_generated),
            "last_expected_improvement": self.last_expected_improvement,
            "observations": [
                {
                    "parameters": [float(x) for x in o.parameters],
                    "cost": float(o.cost),
                }
                for o in self.observations
            ],
        }

    @classmethod
    def from_checkpoint(cls, state):
        optimizer = cls(
            dimensions=state["dimensions"],
            seed=state["seed"],
        )
        for observation in state["observations"]:
            optimizer.observe(
                observation["parameters"],
                observation["cost"],
            )

        generated = state["sampler_generated"]
        if type(generated) is not int or generated < 0:
            raise ValueError("Invalid Sobol checkpoint")

        if generated:
            optimizer.sampler.fast_forward(generated)

        improvement = state["last_expected_improvement"]
        if improvement is not None:
            if not np.isfinite(improvement) or improvement < 0:
                raise ValueError("Invalid expected improvement")

        optimizer.last_expected_improvement = improvement
        return optimizer

    def history(self):
        return [
            {
                "iteration": i + 1,
                "parameters": list(o.parameters),
                "cost": o.cost,
                "best_cost": min(
                    previous.cost
                    for previous in self.observations[:i + 1]
                ),
            }
            for i, o in enumerate(self.observations)
        ]
