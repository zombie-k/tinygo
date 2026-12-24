"""host/desktop/voice/normalizer.py — 确定性文本归一化层（同音纠偏、赘词剥离与中文数词/物理量规整）。"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional, Tuple


@dataclass(frozen=True)
class NormalizedText:
    """归一化结果：始终保留 raw 供日志与 UI 展示，norm 供规则解析与兜底使用。"""

    raw: str
    norm: str
    changes: Tuple[str, ...] = ()


# 全角转半角（保留中文分隔标点 ，；、 供分句器使用）
_FULLWIDTH_MAP = str.maketrans({
    "０": "0", "１": "1", "２": "2", "３": "3", "４": "4",
    "５": "5", "６": "6", "７": "7", "８": "8", "９": "9",
    "．": ".", "＋": "+", "－": "-", "％": "%", "：": ":",
    "（": "(", "）": ")", "　": " ",
})

# 领域同音错字与口语别名表（按长度降序匹配，幂等）
_HOMOPHONE_REPLACEMENTS: Tuple[Tuple[str, str], ...] = tuple(sorted(
    (
        ("超声波雷达", "超声波"),
        ("超生波", "超声波"),
        ("超升波", "超声波"),
        ("声纳", "声呐"),
        ("生呐", "声呐"),
        ("圣呐", "声呐"),
        ("深呐", "声呐"),
        ("声拿", "声呐"),
        ("声那", "声呐"),
        ("声娜", "声呐"),
        ("云太", "云台"),
        ("云抬", "云台"),
        ("运台", "云台"),
        ("云苔", "云台"),
        ("云泰", "云台"),
        ("摄象头", "摄像头"),
        ("摄相头", "摄像头"),
        ("摄像投", "摄像头"),
        ("偏向角", "偏航角"),
        ("偏行角", "偏航角"),
        ("片航角", "偏航角"),
        ("阿克门", "阿克曼"),
        ("阿克慢", "阿克曼"),
        ("阿科曼", "阿克曼"),
        ("阿克满", "阿克曼"),
        ("差数", "差速"),
        ("茶速", "差速"),
        ("插速", "差速"),
        ("叉速", "差速"),
        ("差素", "差速"),
        ("巡线", "循迹"),
        ("寻迹", "循迹"),
        ("寻线", "循迹"),
        ("循线", "循迹"),
        ("避帐", "避障"),
        ("闭障", "避障"),
        ("必障", "避障"),
        ("避章", "避障"),
        ("毕障", "避障"),
        ("掉头", "调头"),
        ("奥夫博德", "offboard"),
        ("奥夫波德", "offboard"),
        ("外部控制", "offboard"),
        ("板外控制", "offboard"),
        ("级连", "级联"),
        ("及联", "级联"),
        ("复位跟踪", "复位跟踪器"),
        ("重置追踪器", "复位跟踪器"),
        ("重置跟踪器", "复位跟踪器"),
    ),
    key=lambda kv: -len(kv[0]),
))

_HOMOPHONE_MAP: dict[str, str] = dict(_HOMOPHONE_REPLACEMENTS)
_HOMOPHONE_RE = re.compile(
    "|".join(re.escape(k) for k, _ in _HOMOPHONE_REPLACEMENTS)
)
_OFFBOARD_EN_RE = re.compile(r"\boff[\s\-]+board\b", re.IGNORECASE)
_RC_EN_RE = re.compile(r"\br\s+c\b", re.IGNORECASE)

# 句首填充词（保护“小车”主语、保护“再”指代、保护“让它自己开”）
_LEAD_FILLER_RE = re.compile(
    r"^(?:"
    r"(?:嗯+|啊+|呃+|额+|哦+|唉+|那个|就是|喂|你好|小车啊|小车子|麻烦你|麻烦|请你|请|帮我|给我|能不能|可以|把)"
    r"|让(?!它自己)"
    r")(?:\s*[，,、]\s*|\s+)?"
)

# 句尾语气词（保护独立“停一下/暂停一下”不改变急停语义，同时保留句中“停一下再走”）
_TRAIL_FILLER_RE = re.compile(
    r"(?:[，,、\s]*(?:一下下|一下|吧|呀|啊|呢|哦|嘛|啦|咯|好不好|可以吗|行不行|行吗))+$"
)

_LEAD_PUNCT_RE = re.compile(r"^[，,。\.！!？?、；;：:~～\s]+")
_TRAIL_PUNCT_RE = re.compile(r"[。！!？?~～\s]+$")
_TRAIL_DOT_RE = re.compile(r"(?<!\d)\.$")
_MULTI_SPACE_RE = re.compile(r"\s+")

_CN_DIGIT = {
    "零": 0, "〇": 0, "一": 1, "二": 2, "两": 2,
    "三": 3, "四": 4, "五": 5, "六": 6, "七": 7, "八": 8, "九": 9,
}
_CN_NUM_CHARS = "零〇一二两三四五六七八九十百"

_CN_DEC_RE = re.compile(r"(?P<int>[零〇一二两三四五六七八九十]+)点(?P<frac>[零〇一二两三四五六七八九]+)")
_ARABIC_HALF_SEC_RE = re.compile(r"(?P<num>\d+)\s*秒钟?半")
_CN_HALF_SEC_RE = re.compile(r"(?P<num>[一二两三四五六七八九十]+)秒钟?半")
_HALF_ONLY_SEC_RE = re.compile(r"半秒钟?")
_SEC_ZHONG_RE = re.compile(r"秒钟")
_ARABIC_S_UNIT_RE = re.compile(r"(?P<num>\d+(?:\.\d+)?)\s*s(?![a-z])")
_DEG_SYM_RE = re.compile(r"(?P<num>\d+(?:\.\d+)?)\s*°")
_NUM_UNIT_SPACE_RE = re.compile(r"(?P<num>\d+(?:\.\d+)?)\s+(?P<unit>度|秒|档|%|厘米|毫米|米|圈)")

# 仅在物理量单位前或数值动词后转换中文整数，避免误伤“一会儿/一下/一点/一眼/一直”
_CN_BEFORE_UNIT_RE = re.compile(
    rf"(?P<num>[{_CN_NUM_CHARS}]+)(?P<unit>度|°|秒|档|%|厘米|毫米|米|圈)"
)
_CN_AFTER_PREFIX_RE = re.compile(
    rf"(?P<prefix>加|减|调高|提高|增加|上调|调低|降低|减少|下调|调到|调至|调成|设为|设置为|改成|改为|水平|俯仰|抬头|低头|左转|右转|左旋|右旋|左偏|右偏|速度档|档位|限速)"
    rf"(?P<num>[{_CN_NUM_CHARS}]+)(?![点会下眼直起样步个秒度档])"
)
_CIRCLE_FRAC_RE = (
    (re.compile(r"四分之一圈"), "90度"),
    (re.compile(r"半圈"), "180度"),
)
_CIRCLE_NUM_RE = re.compile(r"(?P<num>\d+)圈")
_NUM_TRIGGER_CHARS = frozenset("0123456789" + _CN_NUM_CHARS + "半圈°s秒")


def parse_cn_int(s: str) -> Optional[int]:
    """解析 0..999 中文整数（含口语省略如“一百八”->180、“二百七”->270）。"""
    s = s.strip()
    if not s:
        return None
    if s.isdigit():
        return int(s)
    if len(s) == 1 and s in _CN_DIGIT:
        return _CN_DIGIT[s]

    total = 0
    rem = s
    if "百" in rem:
        if rem.count("百") > 1:
            return None
        h_part, rem = rem.split("百", 1)
        if len(h_part) != 1 or h_part not in _CN_DIGIT or _CN_DIGIT[h_part] <= 0:
            return None
        total += _CN_DIGIT[h_part] * 100
        if not rem:
            return total
        if rem[0] in ("零", "〇"):
            tail = rem[1:]
            if len(tail) == 1 and tail in _CN_DIGIT and _CN_DIGIT[tail] > 0:
                return total + _CN_DIGIT[tail]
            return None
        if len(rem) == 1 and rem in _CN_DIGIT and _CN_DIGIT[rem] > 0:
            return total + _CN_DIGIT[rem] * 10

    if "十" in rem:
        if rem.count("十") > 1:
            return None
        t_part, o_part = rem.split("十", 1)
        if t_part == "":
            tens = 1
        elif len(t_part) == 1 and t_part in _CN_DIGIT and _CN_DIGIT[t_part] > 0:
            tens = _CN_DIGIT[t_part]
        else:
            return None
        if o_part == "":
            ones = 0
        elif len(o_part) == 1 and o_part in _CN_DIGIT and _CN_DIGIT[o_part] > 0:
            ones = _CN_DIGIT[o_part]
        else:
            return None
        return total + tens * 10 + ones

    if rem:
        return None
    return total


def _normalize_numbers_and_units(text: str) -> str:
    if not any(ch in _NUM_TRIGGER_CHARS for ch in text):
        return text
    s = text

    # 1. 中文小数：零点五 -> 0.5, 一点五 -> 1.5
    def _rep_dec(m: re.Match[str]) -> str:
        iv = parse_cn_int(m.group("int"))
        if iv is None:
            return m.group(0)
        frac_digits = "".join(str(_CN_DIGIT[ch]) for ch in m.group("frac"))
        return f"{iv}.{frac_digits}"

    s = _CN_DEC_RE.sub(_rep_dec, s)

    # 2. 带“半”秒数：半秒 -> 0.5秒, 1秒半 -> 1.5秒, 两秒半 -> 2.5秒
    s = _HALF_ONLY_SEC_RE.sub("0.5秒", s)
    s = _ARABIC_HALF_SEC_RE.sub(lambda m: f"{int(m.group('num')) + 0.5:g}秒", s)

    def _rep_cn_half(m: re.Match[str]) -> str:
        iv = parse_cn_int(m.group("num"))
        if iv is None or iv <= 0:
            return m.group(0)
        return f"{iv + 0.5:g}秒"

    s = _CN_HALF_SEC_RE.sub(_rep_cn_half, s)
    s = _SEC_ZHONG_RE.sub("秒", s)

    # 3. 圈数分数：四分之一圈 -> 90度, 半圈 -> 180度
    for pat, repl in _CIRCLE_FRAC_RE:
        s = pat.sub(repl, s)

    # 4. 物理量单位前的中文整数（如 二十度 -> 20度, 一百八度 -> 180度, 两秒 -> 2秒, 一圈 -> 1圈）
    def _rep_before_unit(m: re.Match[str]) -> str:
        iv = parse_cn_int(m.group("num"))
        if iv is None:
            return m.group(0)
        unit = "度" if m.group("unit") == "°" else m.group("unit")
        return f"{iv}{unit}"

    s = _CN_BEFORE_UNIT_RE.sub(_rep_before_unit, s)

    # 5. 数值动词后的中文整数（如 速度档加十 -> 速度档加10, 俯仰五十 -> 俯仰50）
    def _rep_after_prefix(m: re.Match[str]) -> str:
        iv = parse_cn_int(m.group("num"))
        if iv is None:
            return m.group(0)
        return f"{m.group('prefix')}{iv}"

    s = _CN_AFTER_PREFIX_RE.sub(_rep_after_prefix, s)

    # 6. 圈数规整：1圈 -> 360度, 2圈 -> 720度（交由限幅器钳位并标注已限幅）
    s = _CIRCLE_NUM_RE.sub(lambda m: f"{int(m.group('num')) * 360}度", s)

    # 7. 英文单位与符号统一：3s -> 3秒, 15° -> 15度, 10 度 -> 10度
    s = _ARABIC_S_UNIT_RE.sub(r"\g<num>秒", s)
    s = _DEG_SYM_RE.sub(r"\g<num>度", s)
    s = _NUM_UNIT_SPACE_RE.sub(r"\g<num>\g<unit>", s)
    return s


def normalize_text(text: str) -> NormalizedText:
    """执行确定性文本归一化，返回 NormalizedText(raw, norm, changes)。"""
    raw = str(text or "").strip()
    if not raw:
        return NormalizedText(raw="", norm="", changes=())

    changes: List[str] = []

    # Step 1: 基础清洗（全角转半角、英文小写、合并空白、去首尾句末标点）
    s = raw.translate(_FULLWIDTH_MAP).lower()
    s = _MULTI_SPACE_RE.sub(" ", s).strip()
    s = _LEAD_PUNCT_RE.sub("", s)
    s = _TRAIL_DOT_RE.sub("", s)
    s = _TRAIL_PUNCT_RE.sub("", s)
    if s != raw:
        changes.append("basic_clean")

    if not s:
        return NormalizedText(raw=raw, norm="", changes=tuple(changes))

    # Step 2: 领域同音错字与别名纠偏（单次最长匹配替换，杜绝链式二次误替换）
    before_homo = s
    s = _OFFBOARD_EN_RE.sub("offboard", s)
    s = _RC_EN_RE.sub("rc", s)

    def _rep_homo(m: re.Match[str]) -> str:
        wrong = m.group(0)
        right = _HOMOPHONE_MAP[wrong]
        changes.append(f"homophone:{wrong}->{right}")
        return right

    s = _HOMOPHONE_RE.sub(_rep_homo, s)
    if s != before_homo and not any(c.startswith("homophone:") for c in changes):
        changes.append("homophone:alias")

    # Step 3: 句首尾口语赘词剥离（迭代剥除句首连续填充词，仅作用于首尾不误伤句中）
    before_filler = s
    while True:
        nxt = _LEAD_FILLER_RE.sub("", s, count=1).strip()
        if nxt == s:
            break
        s = nxt
    s = _TRAIL_FILLER_RE.sub("", s).strip()
    s = _LEAD_PUNCT_RE.sub("", s)
    s = _TRAIL_PUNCT_RE.sub("", s)
    if s != before_filler:
        changes.append("strip_filler")

    if not s:
        return NormalizedText(raw=raw, norm="", changes=tuple(changes))

    # Step 4: 中文数词 / 小数 / 半秒 / 圈数 / 物理量规整
    before_num = s
    s = _normalize_numbers_and_units(s)
    if s != before_num:
        changes.append("num_unit")

    return NormalizedText(raw=raw, norm=s, changes=tuple(changes))
