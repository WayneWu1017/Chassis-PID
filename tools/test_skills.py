"""跨工具 skill 的一致性測試。

正本在 .agents/skills/<name>/SKILL.md（Codex、Antigravity 讀這裡），
.claude/skills/<name>/SKILL.md 是 Claude Code 的轉接檔。兩邊的 name／description
必須逐字相同，格式要符合 Agent Skills 標準（agentskills.io）。

執行：.venv/Scripts/python -m pytest tools -q
"""
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
SKILLS = ["tutor", "hint", "review"]
NAME_RE = re.compile(r"^[a-z0-9]+(-[a-z0-9]+)*$")
CLAUDE_ONLY_WORDS = ["Edit", "Glob", "Grep", "Bash 工具"]


def canonical(name):
    return REPO / ".agents" / "skills" / name / "SKILL.md"


def adapter(name):
    return REPO / ".claude" / "skills" / name / "SKILL.md"


def canonical_rel(name):
    return f".agents/skills/{name}/SKILL.md"


def read_skill(path):
    """回傳 (frontmatter dict, 內文)。frontmatter 每行是 `key: value`。"""
    text = path.read_text(encoding="utf-8")
    assert text.startswith("---\n"), f"{path} 必須以 '---' 開頭（且用 LF 換行）"
    end = text.index("\n---\n", 4)
    meta = {}
    for line in text[4:end].splitlines():
        if not line.strip():
            continue
        key, sep, value = line.partition(": ")
        assert sep, f"{path} 的 frontmatter 行格式不是 'key: value'：{line!r}"
        meta[key.strip()] = value.strip()
    return meta, text[end + len("\n---\n"):]


@pytest.mark.parametrize("name", SKILLS)
def test_canonical_and_adapter_exist(name):
    assert canonical(name).is_file()
    assert adapter(name).is_file()


@pytest.mark.parametrize("name", SKILLS)
def test_name_matches_folder_and_spec(name):
    for path in (canonical(name), adapter(name)):
        meta, _ = read_skill(path)
        assert meta.get("name") == name, path
        assert NAME_RE.match(meta["name"]) and len(meta["name"]) <= 64, path


@pytest.mark.parametrize("name", SKILLS)
def test_description_valid_and_identical(name):
    canon_meta, _ = read_skill(canonical(name))
    adapter_meta, _ = read_skill(adapter(name))
    desc = canon_meta.get("description", "")
    assert adapter_meta.get("description") == desc, "轉接檔的 description 要和正本逐字相同"
    assert 1 <= len(desc) <= 1024
    # 沒加引號的 YAML 字串遇到 ": " 或 " #" 會解析錯或被截斷
    assert ": " not in desc and " #" not in desc


@pytest.mark.parametrize("name", SKILLS)
def test_adapter_points_to_canonical(name):
    _, body = read_skill(adapter(name))
    assert canonical_rel(name) in body
    for other in SKILLS:
        if other != name:
            assert canonical_rel(other) not in body


@pytest.mark.parametrize("name", SKILLS)
def test_canonical_is_tool_neutral(name):
    _, body = read_skill(canonical(name))
    for word in CLAUDE_ONLY_WORDS:
        assert word not in body, f"正本含有 Claude 專屬字樣 {word!r}"


def test_agents_md_rules_are_scoped_and_consistent_with_hint():
    """AGENTS.md 是 Codex／Antigravity 常駐規則：不能和 hint 的 ③ 級／給答案流程矛盾，
    要說明 skill 沒自動載入時怎麼做，並把學習規則的適用範圍和專案維護工作分開。"""
    text = (REPO / "AGENTS.md").read_text(encoding="utf-8")
    assert not text.startswith("---"), "AGENTS.md 不加 frontmatter"
    assert "例外：`hint` skill 依分級規則給的 ③ 虛擬碼與「給答案」流程" in text, "規則 3 要寫明 hint 的 ③ 虛擬碼與給答案流程是例外"
    assert ".agents/skills/<名稱>/SKILL.md" in text and "沒有自動載入" in text
    assert "專案維護" in text, "要說明使用者明確要求的專案維護工作不受學習規則限制"
    assert (REPO / "CLAUDE.md").read_text(encoding="utf-8").strip() == "@AGENTS.md"
