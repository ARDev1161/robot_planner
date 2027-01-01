"""Exercise the actual curl client against a deterministic protocol fixture (no LLM)."""
import http.server
import json
import subprocess
import sys
import threading

class Fixture(http.server.BaseHTTPRequestHandler):
    def do_POST(self):
        data = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.server.requests.append((self.path, data))
        if self.path.endswith("/input_tokens"):
            status, value = self.server.count_status, self.server.count
        elif self.path == "/v1/chat/completions":
            status, value = self.server.completion_status, self.server.completion
        else:
            status, value = 404, {}
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(json.dumps(value).encode())

    def log_message(self, *args):
        pass

def run_case(binary, count, completion, expected, expected_calls, count_status=200,
             completion_status=200):
    with http.server.HTTPServer(("127.0.0.1", 0), Fixture) as server:
        server.requests = []
        server.count, server.count_status = count, count_status
        server.completion, server.completion_status = completion, completion_status
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            result = subprocess.run([binary, f"http://127.0.0.1:{server.server_port}"],
                                    text=True, capture_output=True, timeout=8)
            assert result.returncode == expected, result
            assert len(server.requests) == expected_calls, server.requests
            first_path, first_body = server.requests[0]
            assert first_path == "/v1/chat/completions/input_tokens"
            assert first_body["grammar"] == 'root ::= "NONE"'
            assert first_body["max_tokens"] == 96
            assert first_body["chat_template_kwargs"] == {"enable_thinking": False}
            assert first_body["stream"] is False
            assert first_body["messages"][-1]["content"]=="Bring tea /no_think"
            if expected_calls == 2:
                assert server.requests[1] == ("/v1/chat/completions", first_body)
            if expected == 0:
                assert result.stdout.strip() == "NONE"
        finally:
            server.shutdown()
            thread.join()

def main():
    binary = sys.argv[1]
    result = {"choices": [{"finish_reason": "stop", "message": {"content": "NONE"}}],
              "usage": {"completion_tokens": 2}}
    run_case(binary, {"input_tokens": 1951}, result, 0, 2)
    run_case(binary, {"input_tokens": 1952}, result, 1, 1)
    run_case(binary, {"input_tokens": "500"}, result, 1, 1)
    run_case(binary, {}, result, 1, 1, count_status=404)
    run_case(binary, {"input_tokens": 500}, result, 1, 2, completion_status=503)
    for reason in ("length", "tool_calls", None):
        altered = {"choices": [{"finish_reason": reason, "message": {"content": "NONE"}}]}
        run_case(binary, {"input_tokens": 500}, altered, 1, 2)
    print("8 HTTP protocol integration cases passed")

if __name__ == "__main__":
    main()
