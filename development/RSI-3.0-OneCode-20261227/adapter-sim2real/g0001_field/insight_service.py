"""Restricted Insight9 maintenance on the G1. No configuration, stop or image requests."""
import http.client
import json
import sys
import time

ADDRESS="169.254.40.1"


def api(path, *, start=False):
    if (start and path!="insight-start") or (not start and path not in
            ("ip-config","ros-domain-id","insight-status")):
        raise ValueError("endpoint")
    client=http.client.HTTPConnection(ADDRESS,timeout=4)
    try:
        client.request("POST" if start else "GET","/api/"+path,b"{}" if start else None,
                       headers={"Content-Type":"application/json"})
        response=client.getresponse()
        if response.status!=200:
            raise ValueError("response")
        result=json.loads(response.read(65537))
        if result.get("success") is not True:
            raise ValueError("request")
        return result.get("data",{})
    finally:
        client.close()


def enabled():
    if api("ip-config").get("masterIp")!=ADDRESS or str(api("ros-domain-id").get("rosDomainId"))!="3":
        raise ValueError("camera_identity")
    status=api("insight-status")["enabled"]
    if type(status) is not bool:
        raise ValueError("camera_state")
    return status


if __name__=="__main__":
    if sys.argv[1:] not in (["--status"],["--start-if-disabled"]):
        raise SystemExit(2)
    on=enabled()
    started=False
    if not on and sys.argv[1]=="--start-if-disabled":
        api("insight-start",start=True)
        started=True
        time.sleep(9)
        on=enabled()
    print(json.dumps(dict(enabled=on,started=started,domain=3,exposures=0)))
