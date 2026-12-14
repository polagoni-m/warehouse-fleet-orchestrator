import pytest
from fastapi.testclient import TestClient

from wfo.service import create_app


@pytest.fixture
def client(tmp_path):
    app = create_app(f"sqlite:///{tmp_path / 'test.db'}")
    with TestClient(app) as c:
        yield c


def test_health_and_warehouse(client):
    assert client.get("/health").json()["database"] == "sqlite"
    wh = client.get("/warehouse").json()
    assert wh["width"] == 60 and wh["height"] == 29
    assert len(wh["rows"]) == 29


@pytest.mark.parametrize("algo", ["cbs", "pp", "pibt", "lacam"])
def test_solve_roundtrip(client, algo):
    body = {
        "algorithm": algo,
        "grid": [".....", "##.##", "....."],
        "starts": [[0, 0], [4, 0]],
        "goals": [[4, 0], [0, 0]],
    }
    r = client.post("/solve", json=body)
    assert r.status_code == 200, r.text
    data = r.json()
    if algo in ("pp", "pibt"):
        # Both are incomplete: here the second agent cannot dodge in time (PP)
        # or the pair livelocks (PIBT). The failure must be reported cleanly.
        assert data["success"] or (data["paths"] == [] and data["status"] in ("timeout", "step_limit"))
        return
    assert data["success"] and data["conflicts"] == 0
    assert data["paths"][0][0] == [0, 0] and data["paths"][0][-1] == [4, 0]
    stored = client.get(f"/solves/{data['id']}").json()
    assert stored["soc"] == data["soc"]


def test_solve_on_default_warehouse(client):
    r = client.post("/solve", json={"algorithm": "cbs", "starts": [[3, 0], [10, 0]], "goals": [[10, 0], [3, 0]]})
    assert r.status_code == 200
    assert r.json()["success"]


@pytest.mark.parametrize(
    "body",
    [
        {"starts": [[0, 0]], "goals": []},
        {"grid": ["#.."], "starts": [[0, 0]], "goals": [[2, 0]]},
        {"grid": ["..."], "starts": [[0, 0], [0, 0]], "goals": [[1, 0], [2, 0]]},
        {"grid": ["..."], "starts": [[5, 0]], "goals": [[2, 0]]},
        {"algorithm": "dijkstra", "starts": [[0, 0]], "goals": [[2, 0]]},
        # seeds go to the C++ core as uint64: out-of-range values must be rejected, not crash (HTTP 500)
        {"grid": ["..."], "starts": [[0, 0]], "goals": [[2, 0]], "seed": -1},
        {"grid": ["..."], "starts": [[0, 0]], "goals": [[2, 0]], "seed": 2**70},
        # request size limits
        {"grid": ["." * 257], "starts": [[0, 0]], "goals": [[2, 0]]},
        {"grid": ["."] * 257, "starts": [[0, 0]], "goals": [[0, 2]]},
        {
            "grid": ["." * 256] * 4,
            "starts": [[i % 256, i // 256] for i in range(501)],
            "goals": [[i % 256, 2 + i // 256] for i in range(501)],
        },
    ],
)
def test_solve_validation(client, body):
    assert client.post("/solve", json=body).status_code == 422


@pytest.mark.parametrize("seed", [-1, 2**64])
def test_run_rejects_out_of_range_seed(client, seed):
    assert client.post("/runs", json={"robots": 5, "steps": 10, "seed": seed}).status_code == 422


def test_runs_crud(client):
    r = client.post("/runs", json={"robots": 20, "steps": 200, "seed": 1, "stall_prob": 0.002})
    assert r.status_code == 200, r.text
    run = r.json()
    assert run["violations"] == 0 and run["completed"] > 0
    assert run["config"]["backlog"] == 40
    assert client.get(f"/runs/{run['id']}").json()["timeline"]
    listed = client.get("/runs").json()
    assert [x["id"] for x in listed] == [run["id"]]
    assert client.get("/runs/999").status_code == 404
    assert client.post("/runs", json={"robots": 300, "steps": 5000}).status_code == 422
