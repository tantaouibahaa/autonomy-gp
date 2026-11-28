"""Train the learned longitudinal policy by imitation (behaviour cloning).

The simulator logs (observation, expert acceleration) pairs with
`--log-policy`: one JSON line per decision step, from the rule-based speed
planner, whether it or the learned policy is driving (DAgger: when the
learned policy drives, the expert still labels the states *it* visits).

    python3 tools/train_policy.py results/policy_data/*.jsonl -o autonomy/learning/policy.json

Writes an MLP (tanh hidden layers) as JSON for autonomy/learning/mlp_policy.gd.
"""
import argparse, glob, json, random
import numpy as np
import torch
import torch.nn as nn


def load(paths):
    xs, ys = [], []
    for pattern in paths:
        for p in glob.glob(pattern):
            with open(p) as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    d = json.loads(line)
                    xs.append(d["obs"])
                    ys.append(d["expert"])
    return np.array(xs, dtype=np.float32), np.array(ys, dtype=np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", nargs="+")
    ap.add_argument("-o", "--out", default="autonomy/learning/policy.json")
    ap.add_argument("--hidden", type=int, default=64)
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    torch.manual_seed(args.seed)
    random.seed(args.seed)
    np.random.seed(args.seed)

    x, y = load(args.data)
    print(f"{len(x)} samples, {x.shape[1]} features")
    mean, std = x.mean(0), x.std(0) + 1e-3
    out_bias, out_scale = float(y.mean()), float(y.std() + 1e-3)
    xn = (x - mean) / std
    yn = (y - out_bias) / out_scale
    idx = np.random.permutation(len(x))
    n_val = max(1, len(x) // 10)
    val, tr = idx[:n_val], idx[n_val:]
    X = torch.tensor(xn)
    Y = torch.tensor(yn).unsqueeze(1)

    h = args.hidden
    net = nn.Sequential(nn.Linear(x.shape[1], h), nn.Tanh(), nn.Linear(h, h), nn.Tanh(), nn.Linear(h, 1))
    opt = torch.optim.Adam(net.parameters(), lr=2e-3)
    # Huber: hard braking is rare but matters, don't let it be averaged away.
    loss_fn = nn.HuberLoss(delta=1.0)
    bs = 512
    for epoch in range(args.epochs):
        perm = np.random.permutation(tr)
        net.train()
        for i in range(0, len(perm), bs):
            b = perm[i:i + bs]
            opt.zero_grad()
            loss = loss_fn(net(X[b]), Y[b])
            loss.backward()
            opt.step()
        if epoch % 10 == 0 or epoch == args.epochs - 1:
            net.eval()
            with torch.no_grad():
                pv = net(X[val]).squeeze(1).numpy() * out_scale + out_bias
            mae = np.abs(pv - y[val]).mean()
            print(f"epoch {epoch:3d}  val MAE {mae:.3f} m/s^2")

    layers = []
    for m in net:
        if isinstance(m, nn.Linear):
            layers.append({"w": m.weight.detach().numpy().tolist(), "b": m.bias.detach().numpy().tolist()})
    doc = {"layers": layers, "mean": mean.tolist(), "std": std.tolist(),
           "out_scale": out_scale, "out_bias": out_bias,
           "samples": int(len(x)), "val_mae": float(mae)}
    with open(args.out, "w") as f:
        json.dump(doc, f)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
