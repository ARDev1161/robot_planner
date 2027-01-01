# Constrained llama-server calls

This transport guard does not decide whether a PDDL goal expresses the request.
It prevents a truncated, incomplete or reconfigured backend call from entering
the existing semantic validation stage. It works independently of robot morphology.

The G1 runtime should use the pinned llama.cpp build (533fce6), a single
sequence with 2048 context tokens, and disabled context shifting. Set the ROS
parameter `llm.context_tokens: 2048` to the actual per-sequence capacity.
Default 0 preserves compatibility with older servers that lack token counting;
it does not provide preflight protection. For the enabled guard, the client
posts the identical request to `/v1/chat/completions/input_tokens` before
generation. The server uses its own template and tokenizer. No generation is
requested if input plus maximum output would exhaust the context, if token
counting fails, or if the count is malformed. One token remains reserved.

Constrained calls fix the grammar, message list, token limit, greedy sampling
and non-streaming protocol. Their `llm.extra` allowlist is
`chat_template_kwargs`, `model`, `seed`, `cache_prompt`.
Free conversation retains the previous extra-options behavior. A constrained
response must contain a single nonempty textual choice with finish reason
`stop`, no tool calls, no reported truncation, and no reported exhausted
completion token budget. A syntactically valid but truncated prefix is not a
goal. The semantic validator must still check types, scope and freshness;
none of these transport checks can substitute for that.

Native contract tests and a loopback HTTP protocol fixture exercise the real
JSON and curl client without ROS or model weights. The fixture is not a Qwen
inference result. A real model run with the pinned server is a separate
acceptance gate.

For the pinned Qwen3 fine-tuned deployment set `llm.qwen_no_think: true`
(or `llm.qwen_no_think` in the probe JSON's llm object) together with
`chat_template_kwargs.enable_thinking=false`. The HTTP client appends
` /no_think` to the last user turn exactly once for a constrained call,
before both token counting and generation. The pinned HF template itself
adds only the empty thinking block, not this suffix; the suffix matches the
actual fine-tuning prompt. Other model configurations default to false.
39 native and eight real HTTP protocol checks pass; the updated ROS plugin
also compiled with Jazzy headers. Real Qwen inference is still separate.

