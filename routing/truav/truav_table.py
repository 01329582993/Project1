"""
TRUAV Local State Discretization, Tabular Q-Learning Table,
and Centralized DRL Baseline Engine (Section IV & VI of arXiv:2607.23734v1).

State space (270 compact local states per UAV):
  - demand_dir (9): 0=centered / no unserved demand in 500 m, 1..8=octant toward unserved demand
  - load_lvl   (3): local vehicle density + queue urgency within 500 m
  - nbr_rel    (5): 0=no beacon neighbor within 2R, 1..4=nearest beacon neighbor quadrant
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
    """Per-UAV tabular Q-learning engine with episode & step epsilon-greedy decay."""

    def __init__(
        self,
        rng: np.random.Generator,
        lr: float = 0.15,
        gamma: float = 0.95,
        eps_start: float = 1.0,
        eps_end: float = 0.05,
        eps_decay: float = 0.9985,
        step_eps_decay: float = 0.96,
    ):
        self.rng = rng
        self.lr = float(lr)
        self.gamma = float(gamma)
        self.eps = float(eps_start)
        self.eps_start = float(eps_start)
        self.eps_end = float(eps_end)
        self.eps_decay = float(eps_decay)
        self.step_eps_decay = float(step_eps_decay)
        self.Q = rng.uniform(0.0, 0.01, size=(STATE_DIM, N_ACTIONS))

    def select_action(self, state: int) -> int:
        if self.rng.random() < self.eps:
            return int(self.rng.integers(0, N_ACTIONS))
        return int(np.argmax(self.Q[state]))

    def update(self, state: int, action: int, reward: float, next_state: int):
        td_target = reward + self.gamma * float(np.max(self.Q[next_state]))
        self.Q[state, action] += self.lr * (td_target - self.Q[state, action])

    def decay_eps(self, episode: int):
        """Decay exploration rate at the start of each training episode (B1)."""
        self.eps = max(self.eps_end, self.eps_start * (self.eps_decay ** int(episode)))

    def decay_eps_step(self):
        """Decay exploration rate smoothly per decision step within an episode."""
        self.eps = max(self.eps_end, self.eps * self.step_eps_decay)


class CentralizedActorCritic:
    """
    Centralized DRL coordinator baseline (Chen et al. [12]) using 50-D global state
    with actor-critic TD updates over N UAVs x 16 discrete actions (fixes B9).
    """

    def __init__(self, rng: np.random.Generator, n_uavs: int = 5, gamma: float = 0.95):
        self.rng = rng
        self.n_uavs = int(n_uavs)
        self.gamma = float(gamma)
        in_dim = self.n_uavs * 10
        hid = 48
        self.W1 = rng.normal(0.0, 0.1, size=(in_dim, hid))
        self.b1 = np.zeros(hid, dtype=np.float64)
        self.W_act = rng.normal(0.0, 0.05, size=(hid, self.n_uavs * N_ACTIONS))
        self.b_act = np.zeros(self.n_uavs * N_ACTIONS, dtype=np.float64)
        self.W_val = rng.normal(0.0, 0.05, size=(hid, 1))
        self.b_val = np.zeros(1, dtype=np.float64)
        self.lr_actor = 0.0025
        self.lr_critic = 0.005
        self.eps = 0.30
        self.eps_start = 0.30
        self.eps_end = 0.02
        self._uav_idx = np.arange(self.n_uavs)

    def _forward(self, s_vec: np.ndarray):
        h = np.tanh(s_vec @ self.W1 + self.b1)
        logits = (h @ self.W_act + self.b_act).reshape(self.n_uavs, N_ACTIONS)
        logits -= logits.max(axis=1, keepdims=True)
        exp_l = np.exp(logits)
        probs = exp_l / exp_l.sum(axis=1, keepdims=True)
        val = float((h @ self.W_val + self.b_val)[0])
        return h, probs, val

    def select_actions(self, s_vec: np.ndarray):
        h, probs, val = self._forward(s_vec)
        cdfs = np.cumsum(probs, axis=1)
        u = self.rng.random((self.n_uavs, 1))
        actions = np.argmax(cdfs >= u, axis=1)
        if self.rng.random() < self.eps:
            rand_i = int(self.rng.integers(0, self.n_uavs))
            actions[rand_i] = int(self.rng.integers(0, N_ACTIONS))
        return actions, s_vec, h, probs, val

    def update(self, s_obs, h, probs, val, actions, global_reward: float, next_s_vec: np.ndarray):
        _, _, next_val = self._forward(next_s_vec)
        adv = float(np.clip(global_reward + self.gamma * next_val - val, -2.0, 2.0))

        dh_v = -adv * self.W_val[:, 0]
        self.W_val[:, 0] += self.lr_critic * adv * h
        self.b_val[0] += self.lr_critic * adv

        d_logits = -probs.copy()
        d_logits[self._uav_idx, actions] += 1.0
        d_logits *= (adv / max(self.n_uavs, 1))
        d_logits_flat = d_logits.reshape(-1)

        dh_a = self.W_act @ d_logits_flat
        self.W_act += self.lr_actor * np.outer(h, d_logits_flat)
        self.b_act += self.lr_actor * d_logits_flat

        dh = (dh_a - dh_v) * (1.0 - h * h)
        self.W1 += self.lr_actor * np.outer(s_obs, dh)
        self.b1 += self.lr_actor * dh

    def decay_eps(self, episode: int, eps_decay: float = 0.9985):
        self.eps = max(self.eps_end, self.eps_start * (eps_decay ** int(episode)))

    def decay_eps_step(self, step_decay: float = 0.96):
        self.eps = max(self.eps_end, self.eps * step_decay)
