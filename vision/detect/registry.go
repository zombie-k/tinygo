package detect

import (
	"fmt"
	"sort"
	"strings"
	"sync"
)

// MatcherSpec 描述检测器插件的纯 Go 识别能力与 CLI 别名（开闭原则：新增模型仅需新建子包自注册）。
type MatcherSpec struct {
	Kind    Kind
	Aliases []string
	Match   func(inputs, outputs []TensorIO) error
}

var (
	matcherMu   sync.RWMutex
	matchers    = map[Kind]MatcherSpec{}
	matcherList []Kind
	aliasToKind = map[string]Kind{}
)

// RegisterMatcher 注册一个检测器插件的纯 Go 布局匹配器与别名（通常在子包 init 中调用）。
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

// RegisteredKinds 返回已注册的所有检测器类型（字典序）。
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

// NormalizeKind 解析并规范化检测器名称（""/"auto" -> KindAuto，支持别名）。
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

// InferKind 遍历所有已注册插件的 Matcher 自动判别 ONNX 模型类型。
func InferKind(inputs, outputs []TensorIO) (Kind, error) {
	matcherMu.RLock()
	specs := make([]MatcherSpec, 0, len(matcherList))
	for _, k := range matcherList {
		specs = append(specs, matchers[k])
	}
	matcherMu.RUnlock()

	if len(specs) == 0 {
		return "", fmt.Errorf("no detector plugins registered")
	}
	var reasons []string
	for _, sp := range specs {
		if err := sp.Match(inputs, outputs); err == nil {
			return sp.Kind, nil
		} else {
			reasons = append(reasons, fmt.Sprintf("%s: %v", sp.Kind, err))
		}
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
