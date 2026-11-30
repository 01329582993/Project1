"""
TRUAV Local State Discretization & Tabular Q-Learning Table
(Section IV of arXiv:2607.23734v1).

State space (270 compact local states per UAV):
  - demand_dir (9): 0=centered over dense demand, 1..8=octant toward unserved demand
  - load_lvl   (3): local vehicle density + queue urgency
  - nbr_rel    (5): 0=no neighbor within 2R, 1..4=nearest neighbor quadrant
  - rsu_bin    (2): 0=within 1800 m of an RSU, 1=far (> 1800 m)

Reward Eq. (1):
  r_i(t) = alpha * R_relay + beta * R_cov - gamma * R_eng - delta * R_ov
"""

import numpy as np


N_DEM_DIR = 9
N_LOAD_LVL = 3
N_NBR_REL = 5
N_RSU_BIN = 2
STATE_DIM = N_DEM_DIR * N_LOAD_LVL * N_NBR_REL * N_RSU_BIN  # 270
N_ACTIONS = 16


class TruavQTable:
    """Per-UAV tabular Q-learning engine with epsilon-greedy exploration."""

    def __init__(
        self,
        rng: np.random.Generator,
        lr: float = 0.15,
        gamma: float = 0.95,
        eps_start: float = 1.0,
        eps_end: float = 0.05,
        eps_decay: float = 0.9985,
    ):
        self.rng = rng
        self.lr = float(lr)
        self.gamma = float(gamma)
        self.eps = float(eps_start)
        self.eps_start = float(eps_start)
        self.eps_end = float(eps_end)
        self.eps_decay = float(eps_decay)
        self.Q = rng.uniform(0.0, 0.01, size=(STATE_DIM, N_ACTIONS))

    def select_action(self, state: int) -> int:
        if self.rng.random() < self.eps:
            return int(self.rng.integers(0, N_ACTIONS))
        return int(np.argmax(self.Q[state]))

    def update(self, state: int, action: int, reward: float, next_state: int):
        td_target = reward + self.gamma * float(np.max(self.Q[next_state]))
        self.Q[state, action] += self.lr * (td_target - self.Q[state, action])

    def decay_eps(self, episode: int):
        self.eps = max(self.eps_end, self.eps_start * (self.eps_decay ** episode))
