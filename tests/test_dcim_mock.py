import pytest
from fastapi.testclient import TestClient

from dcim_mock.main import app, state


@pytest.fixture()
def client():
    state.reset()
    return TestClient(app)


def test_initial_state(client):
    racks = client.get("/racks").json()
    assert set(racks) == {"1", "2", "3", "4"}
    slots = client.get("/racks/2").json()
    assert len(slots) == 42
    assert all(s["led"] == "green" and s["health"] == "healthy" for s in slots)


def test_fault_injection_creates_ticket_and_alters_slot(client):
    r = client.post("/faults", json={"rack": 2, "u_slot": 18})
    assert r.status_code == 201
    slot = client.get("/racks/2/slots/18").json()
    assert slot["led"] == "amber" and slot["temp_c"] > 50
    assert len(client.get("/tickets").json()) == 1


def test_service_blocked_until_drained(client):
    client.post("/faults", json={"rack": 2, "u_slot": 18})
    assert client.get("/racks/2/slots/18/safe_to_service").json()["safe"] is False
    assert client.post("/racks/2/slots/18/replaced").status_code == 409


def test_full_remediation_closes_ticket(client):
    client.post("/faults", json={"rack": 2, "u_slot": 18})
    client.post("/racks/2/slots/18/drain")
    assert client.get("/racks/2/slots/18/safe_to_service").json()["safe"] is True
    assert client.post("/racks/2/slots/18/replaced").status_code == 200
    status = client.get("/racks/2/slots/18/status").json()
    assert status["status"] == "healthy" and status["led"] == "green"
    assert client.get("/tickets").json() == []
    assert len(client.get("/tickets?active_only=false").json()) == 1


def test_bad_addressing(client):
    assert client.get("/racks/9").status_code == 404
    assert client.get("/racks/1/slots/43").status_code == 404
