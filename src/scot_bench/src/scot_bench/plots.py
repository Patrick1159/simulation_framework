"""Optional matplotlib (Agg) access. Plot functions return False when matplotlib is unavailable."""


def get_plt():
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        return plt
    except Exception:  # pragma: no cover - depends on environment
        return None
