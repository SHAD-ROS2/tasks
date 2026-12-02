"""Frozen elbow policy shared by the headless and ROS 2 runners."""
from dataclasses import dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Policy:
    joint_name: str
    period_ms: int
    position_limits_rad: list
    delta_limit_rad: float
    mean: list
    scale: list
    hidden_weight: list
    hidden_bias: list
    output_weight: list
    output_bias: float

    @classmethod
    def load(cls, path: Path):
        spec = json.loads(Path(path).read_text(encoding="utf-8"))
        if spec["observation_order"] != ["q", "dq", "q_goal"]:
            raise ValueError("Expected observations in [q, dq, q_goal] order")
        return cls(**{name: spec[name] for name in cls.__dataclass_fields__})

    def target(self, q: float, dq: float, q_goal: float) -> float:
        obs = (q, dq, q_goal)
        if not all(math.isfinite(value) for value in obs):
            raise ValueError("Joint observation and goal must be finite")
        x = [(value - mean) / scale for value, mean, scale in zip(obs, self.mean, self.scale)]
        hidden = [math.tanh(sum(w * v for w, v in zip(weights, x)) + bias)
                  for weights, bias in zip(self.hidden_weight, self.hidden_bias)]
        delta = sum(w * h for w, h in zip(self.output_weight, hidden)) + self.output_bias
        delta = max(-self.delta_limit_rad, min(self.delta_limit_rad, delta))
        lower, upper = self.position_limits_rad
        return max(lower, min(upper, q + delta))
