package detect

import (
	"fmt"
	"sort"
	"strings"
	"sync"
)

// ============================================================================
// 纯 Go 插件元数据与自动判别注册表（满足开闭原则）
// ============================================================================
//
// 设计原理（参考 Go 标准库 image / database/sql）：
//  1. vision/detect 核心包不知道有哪些具体模型存在，不硬编码 YOLO 或 UltraFace；
//  2. 每个模型子包（vision/detect/yolo、vision/detect/ultraface 等）在纯 Go 的 init()
//     中调用 RegisterMatcher，声明自己的：
//       - 主标识 Kind（如 "yolo"、"ultraface"）
//       - 命令行别名 Aliases（如 "yolov8"、"face"）
//       - 匹配函数 Match(inputs, outputs []TensorIO) error（返回 nil 表示该 ONNX 属于本插件）
//  3. 因此未来新增第 3、第 4 个模型时，只需新建子包并在 cmd 入口增加一行 blank import
//     （_ ".../vision/detect/retinaface"），vision/detect 与 vision/follow 零代码改动。

// MatcherSpec 描述一个检测器插件的纯 Go 识别能力与 CLI 别名。
type MatcherSpec struct {
	// Kind 是插件的规范名称（小写唯一，不能为 "auto"）。
	Kind Kind
	// Aliases 是允许命令行/配置使用的可选别名（不区分大小写，如 "yolov8"、"face"）。
	Aliases []string
	// Match 判断给定的 ONNX 输入/输出张量签名是否属于本插件：
	// 返回 nil 表示匹配成功；返回非 nil 错误时用于拼接自动探测失败的诊断报告。
	Match func(inputs, outputs []TensorIO) error
}

var (
	matcherMu   sync.RWMutex
	matchers    = map[Kind]MatcherSpec{}
	matcherList []Kind // 保持注册顺序，用于确定性遍历
	aliasToKind = map[string]Kind{}
)

// RegisterMatcher 注册一个检测器插件的纯 Go 匹配器与别名。
// 通常在模型子包纯 Go 文件的 init() 中调用。
func RegisterMatcher(spec MatcherSpec) {
	norm := strings.ToLower(strings.TrimSpace(string(spec.Kind)))
	if norm == "" || Kind(norm) == KindAuto || spec.Match == nil {
		panic(fmt.Sprintf("detect: invalid matcher registration kind=%q", spec.Kind))
	}
	k := Kind(norm)
	spec.Kind = k

	matcherMu.Lock()
	defer matcherMu.Unlock()

	if _, exists := matchers[k]; !exists {
		matcherList = append(matcherList, k)
	}
	matchers[k] = spec
	aliasToKind[norm] = k
	for _, a := range spec.Aliases {
		al := strings.ToLower(strings.TrimSpace(a))
		if al != "" && al != string(KindAuto) {
			aliasToKind[al] = k
		}
	}
}

// RegisteredKinds 返回当前进程中已注册的所有检测器类型（字典序排序）。
func RegisteredKinds() []Kind {
	matcherMu.RLock()
	defer matcherMu.RUnlock()
	out := make([]Kind, 0, len(matchers))
	for k := range matchers {
		out = append(out, k)
	}
	sort.Slice(out, func(i, j int) bool { return out[i] < out[j] })
	return out
}

// NormalizeKind 解析并规范化命令行传入的检测器名称：
//   - "" 或 "auto" -> KindAuto
//   - 已注册的 Kind 或其 Aliases -> 对应规范 Kind
//   - 未知名称 -> 返回包含当前可用插件列表的清晰错误
func NormalizeKind(raw string) (Kind, error) {
	s := strings.ToLower(strings.TrimSpace(raw))
	if s == "" || s == string(KindAuto) {
		return KindAuto, nil
	}
	matcherMu.RLock()
	k, ok := aliasToKind[s]
	matcherMu.RUnlock()
	if ok {
		return k, nil
	}
	return "", fmt.Errorf("unsupported detector %q (available: auto, %s)", raw, formatKinds(RegisteredKinds()))
}

// InferKind 遍历所有已注册的插件 Matcher，自动判别 ONNX 输入/输出张量所属的模型插件。
// 若没有任何插件匹配，返回包含每个已注册插件拒绝原因的诊断信息，便于排查模型导出参数。
func InferKind(inputs, outputs []TensorIO) (Kind, error) {
	matcherMu.RLock()
	specs := make([]MatcherSpec, 0, len(matcherList))
	for _, k := range matcherList {
		specs = append(specs, matchers[k])
	}
	matcherMu.RUnlock()

	if len(specs) == 0 {
		return "", fmt.Errorf("no detector plugins registered (did you blank-import vision/detect/yolo or vision/detect/ultraface?)")
	}

	var reasons []string
	for _, sp := range specs {
		err := sp.Match(inputs, outputs)
		if err == nil {
			return sp.Kind, nil
		}
		reasons = append(reasons, fmt.Sprintf("%s: %v", sp.Kind, err))
	}
	return "", fmt.Errorf("auto-detect model failed (%s)", strings.Join(reasons, "; "))
}

func formatKinds(kinds []Kind) string {
	if len(kinds) == 0 {
		return "<none>"
	}
	parts := make([]string, len(kinds))
	for i, k := range kinds {
		parts[i] = string(k)
	}
	return strings.Join(parts, ", ")
}
