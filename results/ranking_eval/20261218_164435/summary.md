# Ranking evaluation 20261218_164435

Building `IDAC_Model_llm.json`, 1 object(s), 15 start room(s), softmax T = 0.1, RRF k = 60, LLM temperature 0.0, 1 repeat(s). Walks: all rooms are candidates, perfect detection, mean over start rooms (m).

| model | prompt | calls ok | mean rank of true room | mean p(true) | true room in default candidates | walk HK | walk BLR | walk RRF | walk direct |
|---|---|---|---|---|---|---|---|---|---|
| qwen3.6:27b | 1 | 1/1 | 1.00 | 0.497 | 1/1 | 61.5 | 11.6 | 16.8 | 11.6 |
| qwen3.6:27b | 2 | 1/1 | 1.00 | 0.632 | 1/1 | 61.5 | 11.6 | 14.4 | 11.6 |
| qwen3.6:35b | 1 | 1/1 | 1.00 | 0.564 | 1/1 | 61.5 | 12.2 | 27.4 | 11.6 |
| qwen3.6:35b | 2 | 1/1 | 1.00 | 0.514 | 1/1 | 61.5 | 11.6 | 24.1 | 11.6 |
| qwen3.8:27b | 1 | 1/1 | 3.00 | 0.017 | 0/1 | 61.5 | 35.7 | 32.9 | 11.6 |
| qwen3.8:27b | 2 | 1/1 | 2.00 | 0.232 | 1/1 | 61.5 | 25.2 | 26.5 | 11.6 |

Per object: see rows.csv; every model reply with scores and reasoning: rankings.json.
