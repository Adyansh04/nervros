# Models

Which models answer is configuration, never code. The models file, which the profile names, lists
providers (endpoints), the models on them, shared quotas and, for each role, the order to try
models in. [`profiles/example/models.toml`](../profiles/example/models.toml) has a local model and
a free OpenRouter one.

## Providers

```toml
[[provider]]
id = "local"
kind = "openai_compat"
base_url = "http://127.0.0.1:8081/v1"
timeout_s = 120

[[provider]]
id = "openrouter"
kind = "openai_compat"
base_url = "https://openrouter.ai/api/v1"
key = { file = "~/.config/openrouter.key" }
free_only = true
headers = { "X-Title" = "NervROS" }
```

- `kind` is `openai_compat` for anything that speaks OpenAI's chat completions: llama.cpp, Ollama,
  vLLM, OpenRouter, Groq. `gemini_interactions` is Google's Gemini, whose key travels only in the
  `x-goog-api-key` header, never in a URL. `anthropic` is Claude's Messages API, with the key in
  `x-api-key` and the prompt cached between calls: the tools and the system prompt on their own,
  the conversation at its end.
- An `openai_compat` provider needs `base_url`; another kind takes one for a gateway or proxy in
  front of the provider. Its `headers` go with each request, and `timeout_s` (60 by default)
  bounds each call: the whole reply, or for a model with `stream = true` each silence in it, so a
  long reply that keeps coming is not cut.
- `key` is `{ file = "..." }` or `{ env = "NAME" }`, and absent for a local server. Keys are never
  logged. A key that cannot be read leaves its provider's models out, and says why when one of
  them is asked, rather than stopping the app.

Only free models run:

- On OpenRouter every id must end in `:free`, and `openrouter/...` and `stealth/...` ids are
  refused. This is checked when the file loads and before every request.
- `nervros-cli models --check` also checks the prices OpenRouter lists and reads its count of free
  requests today. `free_only = true` says so for OpenRouter, and `false` is refused.
- Elsewhere a free tier is a property of the key, which nothing here can check, so `free_only` is
  refused there: use a free-tier key.

The one exception is a paid provider with a budget, which NervROS stops calling before it is spent:

```toml
[[provider]]
id = "anthropic"
kind = "anthropic"
key = { file = "~/.config/claude.key" }
budget = { usd = 95.0, spent_file = "~/.config/nervros/claude-spend.json" }

[[model]]
id = "claude-haiku-5.5"
provider = "anthropic"
model = "claude-haiku-5-5"
vision = true
tools = true
max_tokens = 16000
context = 90000
price = { input = 0.10, output = 0.50, cache_read = 0.01, cache_write = 0.125 }
```

- An `anthropic` provider needs a `budget`, and each model on a budgeted provider a `price` in US
  dollars per million tokens; the file is refused without them. An `anthropic` model also needs
  `max_tokens`, the longest reply, which the API requires.
- Each call's fresh, cached, cache-written and reply tokens are priced and added to `spent_file`,
  under a file lock that every NervROS process on the machine shares, so a new state directory or
  a second process does not start the count again. The file is replaced whole, never rewritten in
  place. No call starts once the spend reaches `usd`; the role's chain goes on to the next model.
  A spend file that cannot be read counts as spent, and so does the budget of a process that
  could not write one. Another process's spend shows within two seconds.
- Set `usd` below the key's credit: a call in flight is counted when it returns. A call cut off by
  a stop is counted by its prompt alone, as its reply's tokens are not known, and a reply that
  carries no token count is priced on its prompt as NervROS counts it.

## Models

```toml
[[model]]
id = "nemotron-super-or"                        # the name used in roles and the logs
provider = "openrouter"
model = "nvidia/nemotron-3-super-120b-a12b:free"  # the provider's own name
tools = true
limits = { rpm = 20, pool = "openrouter_free" }
privacy = { trains = true }                     # free endpoints may train on what they get
```

| Key | Default | |
|---|---|---|
| `vision` | `false` | Takes images. A turn with an image skips models without it. |
| `tools` | `false` | Calls tools. The agent needs it for anything but plain text. |
| `limits.rpm`, `limits.rpd` | none | Requests per minute and per day for this model. |
| `limits.pool` | none | A shared daily quota, from `[pools]`, such as OpenRouter's free requests across all its free models. |
| `privacy.local` | `false` | Runs on this machine; see the profile's `[privacy]`. |
| `privacy.trains` | `false` | The provider may train on what it is sent. |
| `params` | none | Request fields passed to the provider as they are, such as Gemini's `{ generation_config = { thinking_level = "low" } }`. |
| `context` | none | Its context window in tokens; see below. Unset, only a conversation of more than 200 messages is condensed. |
| `stream` | `false` | Its replies appear word by word in the window. |
| `price` | none | US dollars per million tokens: `input`, `output`, `cache_read`, `cache_write`; needed on a budgeted provider. |
| `max_tokens` | none | The longest reply, in tokens; needed on `anthropic`, and the bound on a streamed reply. |
| `max_tokens_field` | none | The request field `max_tokens` goes out in when the API names it otherwise: `"max_completion_tokens"` for OpenAI's reasoning models, which refuse `max_tokens`. Their `reasoning_effort` goes in `params`. |
| `tool_list` | all | The agent's tools this model is given, by name or pattern (`"nav_*"`), for one that chooses badly among many; `stop` and `ask` it always has. See below. |
| `tool_search` | `true` | It can look up the tools `tool_list` leaves out, and call them. |
| `advice` | none | What it is told beyond the rules every model gets: what it, or this robot with it, gets wrong. |
| `examples` | none | Requests and the calls they should lead to, `{ ask = "Where are my keys?", call = 'recall {"query": "keys"}' }`, told after `advice`. |

A conversation is only added to: the system prompt, the tools and every earlier message go out as
they were, and what has changed meanwhile, such as what Nav2 is doing, is told with the newest
message. A provider's cache then holds all but the newest message, and Claude keeps the reasoning
of its earlier replies, which it loses after anything that changes.

With a `tool_list`, the model gets two tools more: `find_tool` looks up the others by what they do,
and `use_tool` calls one, checked, approved and logged as a call of its own. What the operator asks
is looked up for it as well: the definitions of tools that fit the words well come with the request,
since a small model seldom looks for what it does not see. The list and both tools stay the same
through a session, so a local server's prompt cache holds. Measure before you shorten: Qwen3.5-9B
did better with all 59 of the G1's tools than with 21 of them, search or not.

With `context` set, the conversation is condensed before a turn once it passes half the window (or
200 messages, with or without `context`). Tool results before the operator's newest message are cut
to a line, and when that leaves more than a quarter of the window, a `summarise` model sums up the
older part as goal, done, open and facts. Within a turn, each request is cut to fit. A request the
model still refuses as too long for its window, as a model without `context` may, is condensed once
more and asked again, unless the turn already acted. The window shows how full it is; `/compact`
condenses it at once, and right-clicking a message condenses everything up to it.

```toml
[pools]
openrouter_free = { rpd = 50 }
```

## Roles

```toml
[roles]
routine = ["qwen3.5-9b-local"]        # conversation and tool calls
plan = ["gemini-3.8-flash"]           # advice when the routine model's plans keep failing
plan_check = ["gemini-3.8-flash"]     # a second opinion on each plan before it is shown
vision_check = ["qwen3.5-9b-local"]   # questions about a camera frame the chat model cannot see
summarise = ["qwen3.5-9b-local"]      # condensing the conversation
segment = ["gemini-3.5-flash-lite"]   # outlines for `segment`, points for `point`
witness = ["er2-witness"]             # whether frames from before and after a mission show it done
moment = ["er2-moment"]               # which of a run of frames shows it; vision_check confirms
watch = ["gemini-3.5-flash-lite"]     # whether a frame shows what a watch waits for, every 15 s
scene_check = ["er2-scene"]           # a plan the checks flagged, against what the cameras show
review = ["gemini-3.5-flash-lite"]    # [review]: the checklist's items in an object's crops
review_confirm = ["gemini-3.8-flash"] # [review]: a second model's look before any PASS
```

A turn tries its role's models in order. It skips a model that lacks what the turn needs, is over a
limit, or would break the privacy mode. `[roles]` must be there, even empty.

- Local models not in the list are tried after the others, except for `segment`, `plan_check` and
  `plan`. For those only the models listed are asked: outlining is a skill few models have, and a
  second opinion from the same model is no second opinion.
- `review` and `review_confirm` are asked only for the models listed, and may not share a model
  (a confirmation by the model that screened is none); both are off while their lists are empty.
- `witness`, `moment` and `watch` left out use `vision_check`'s list. `plan_check` and
  `scene_check` are off while their lists are empty; `scene_check` sees camera frames and
  `plan_check` never does, so text in the scene cannot talk to the plan's critic.
- To share a scarce model's day between uses, give it one `[[model]]` id per use, each with its
  own `rpd`, and one pool for the provider's whole quota: on the G1, Gemini Robotics-ER 2's 20 a
  day are 10 for `witness`, 6 for `moment` and 4 for `scene_check`, and a use whose share is spent
  moves on to its next model. `nervros-cli models` shows what each has used today.
- `plan` is asked once a request's plans have failed their checks twice, with the request, the
  skills, the last plan and what was wrong with it. Its few lines of advice go back to the routine
  model with the failure. It is asked only when its list differs from `routine`'s, and a model out
  of quota gives no advice.
- A model that fails before the robot has acted is replaced by the next one. Once the robot has
  acted, the turn ends instead of repeating the action.

Gemini's free tier outlines well:

```toml
[[provider]]
id = "gemini"
kind = "gemini_interactions"
key = { file = "~/.config/gemini.key" }

[[model]]
id = "gemini-3.5-flash-lite"
provider = "gemini"
model = "gemini-3.5-flash-lite"
vision = true
limits = { rpm = 10, rpd = 250 }
privacy = { trains = true }
```

## Quotas

Every request is counted, per model and per pool, in `~/.local/state/nervros/quota.json`
(`$XDG_STATE_HOME/nervros` when set). A turn that calls tools makes several requests, and one the
quota refuses ends the turn there. Days roll over at midnight UTC, and for Gemini at midnight
Pacific time, as the providers count them.

- A model answering 429 is set aside for as long as the provider asks, in its `Retry-After` or,
  as Gemini does, in the reply's `retryDelay`, a minute without either, and never past its
  provider's next midnight, when a spent daily quota comes back.
- A model whose server does not answer, such as a local model that is not running, or whose
  streamed reply goes silent for `timeout_s`, is tried last for a minute, by that process alone,
  so its turns meanwhile go quietly to the next model.
- A busy model (a 5xx, such as Gemini's 503 under load) is asked once more two seconds later,
  unless part of the turn already came back. The last model of a chain is asked up to three more
  times, after 2, 5 and 10 s, and the chat says so after the first.
- A request that gets no connection, or whose connection breaks before a reply came, goes out once
  more at once. That can count twice against the provider's limits.
- When every model of a turn is held back and the first per-minute limit or 429 lifts within a
  minute, as after a burst of calls on free tiers, the turn says so and waits for it, once. Daily
  limits still end the turn at once.
- A model that takes over from another gets the conversation without the other's reasoning, which
  Gemma refuses with a 400. A model carrying on gets its own reasoning back.

The app's top bar shows the answering model with today's count. The Agent tab's Models list shows
every role's chain and why a model is skipped.
