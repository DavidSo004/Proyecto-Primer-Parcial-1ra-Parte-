"""Four-car starting grid on the Zandvoort finish straight."""
from dataclasses import dataclass
from pathlib import Path

CONTROL_MS = 52
PROJECT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class Car:
    name: str
    namespace: str
    prefix: str
    limit: float
    grid_m: float
    color: str

    @property
    def odom(self):
        return f'/{self.namespace}/odom'

    @property
    def scan(self):
        return f'/{self.prefix}scan'

    @property
    def drive(self):
        return f'/{self.prefix}drive'


GRID = (
    Car('ego', 'ego_racecar', '', 11.0, 7.0, '0.12 0.35 0.95 1'),
    Car('orange', 'opp_racecar', 'opp_', 6.2, 12.0, '1.0 0.57 0.1 1'),
    Car('green', 'green_racecar', 'green_', 5.0, 17.0, '0.13 0.80 0.30 1'),
    Car('purple', 'purple_racecar', 'purple_', 4.0, 22.0, '0.67 0.22 0.90 1'),
)
