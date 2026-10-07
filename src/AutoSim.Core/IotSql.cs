using System.Globalization;
using System.Text;
using System.Text.Json.Nodes;

namespace AutoSim.Core;

/// <summary>MQTT トピックの検証とトピックフィルターの照合(AWS IoT Core の制約に合わせる)。</summary>
public static class MqttTopic
{
    public const int MaxTopicBytes = 256;
    public const int MaxSlashes = 7;
    public const int MaxPayloadBytes = 128 * 1024;

    /// <summary>
    /// 発行(PUBLISH)するトピックの検証。AWS IoT Core のクォータ: 256 バイト以内・スラッシュ 7 個まで
    /// (Basic Ingest の先頭 "$aws/rules/ルール名/" の 3 個は数えない)・ワイルドカード禁止・"$" 始まりは予約。
    /// </summary>
    public static string? ValidatePublish(string topic)
    {
        if (string.IsNullOrEmpty(topic)) return "トピックが空です";
        if (topic.Contains('+') || topic.Contains('#')) return "発行トピックにワイルドカード(+ #)は使えません";
        var body = topic;
        if (topic.StartsWith("$aws/rules/", StringComparison.Ordinal))
        {
            var rest = topic["$aws/rules/".Length..];
            var slash = rest.IndexOf('/');
            body = slash < 0 ? "" : rest[(slash + 1)..];
        }
        else if (topic.StartsWith('$') && !topic.StartsWith("$aws/things/", StringComparison.Ordinal))
            return "\"$\" で始まるトピックは AWS IoT の予約です";
        if (Encoding.UTF8.GetByteCount(body) > MaxTopicBytes) return $"トピックが {MaxTopicBytes} バイトを超えています";
        if (body.Count(c => c == '/') > MaxSlashes) return $"スラッシュが {MaxSlashes} 個を超えています";
        if (topic.StartsWith('/')) return "先頭のスラッシュは避ける(階層として数えられる)";
        return null;
    }

    /// <summary>MQTT のトピックフィルター照合(+ は 1 階層、# は残り全部)。</summary>
    public static bool Matches(string filter, string topic)
    {
        var f = filter.Split('/'); var t = topic.Split('/');
        for (int i = 0; i < f.Length; i++)
        {
            if (f[i] == "#") return true;
            if (i >= t.Length) return false;
            if (f[i] == "+") continue;
            if (f[i] != t[i]) return false;
        }
        return f.Length == t.Length;
    }
}

/// <summary>
/// AWS IoT SQL(SQL バージョン 2016-03-23)のサブセットを解釈する小さなエンジン。
///   SELECT 項目[, ...] FROM 'トピックフィルター' [WHERE 条件]
/// 対応: *、ドット区切りの JSON パス、AS 別名、数値/文字列/真偽リテラル、+ - * /、比較(= &lt;&gt; &lt; &gt; &lt;= &gt;=)、
///       AND / OR / NOT、括弧、関数 topic(n)・timestamp()・clientid()・abs()・round()。
/// 本物のルールエンジンのすべての機能(CASE、入れ子クエリ、外部関数等)は扱わない。
/// </summary>
public sealed class IotSqlRule
{
    public string Sql { get; }
    public string TopicFilter { get; }
    private readonly List<(Expr expr, string? alias, bool star)> _select = [];
    private readonly Expr? _where;

    public IotSqlRule(string sql)
    {
        Sql = sql;
        var p = new Parser(Lexer.Lex(sql));
        p.Expect("SELECT");
        do
        {
            if (p.Accept("*")) { _select.Add((new Lit(null), null, true)); continue; }
            var e = p.ParseExpr();
            string? alias = null;
            if (p.Accept("AS")) alias = p.Ident();
            _select.Add((e, alias, false));
        } while (p.Accept(","));
        p.Expect("FROM");
        TopicFilter = p.StringLit();
        if (p.Accept("WHERE")) _where = p.ParseExpr();
        p.End();
    }

    /// <summary>メッセージに対してルールを評価。条件不成立やトピック不一致なら null。</summary>
    /// <param name="basicIngest">Basic Ingest($aws/rules/ルール名)で直接起動された場合は FROM のトピック照合を行わない。</param>
    public JsonObject? Evaluate(string topic, JsonObject payload, string clientId, long timestampMs, bool basicIngest = false)
    {
        if (!basicIngest && !MqttTopic.Matches(TopicFilter, topic)) return null;
        var ctx = new Ctx(topic, payload, clientId, timestampMs);
        if (_where is not null && !Truthy(_where.Eval(ctx))) return null;
        var outp = new JsonObject();
        int n = 0;
        foreach (var (e, alias, star) in _select)
        {
            if (star) { foreach (var kv in payload) outp[kv.Key] = kv.Value?.DeepClone(); continue; }
            var v = e.Eval(ctx);
            var name = alias ?? (e is Path p ? p.Parts[^1] : $"_{++n}");
            outp[name] = ToNode(v);
        }
        return outp;
    }

    private static bool Truthy(object? v) => v switch { bool b => b, null => false, double d => d != 0, string s => s.Length > 0, _ => true };
    private static JsonNode? ToNode(object? v) => v switch
    {
        null => null, double d => JsonValue.Create(d), long l => JsonValue.Create(l), bool b => JsonValue.Create(b),
        string s => JsonValue.Create(s), JsonNode n => n.DeepClone(), _ => JsonValue.Create(v.ToString()),
    };

    // ---------------- 内部: 字句解析・構文解析・評価 ----------------
    private sealed record Ctx(string Topic, JsonObject Payload, string ClientId, long Ts);
    private abstract record Expr { public abstract object? Eval(Ctx c); }
    private sealed record Lit(object? V) : Expr { public override object? Eval(Ctx c) => V; }
    private sealed record Path(string[] Parts) : Expr
    {
        public override object? Eval(Ctx c)
        {
            JsonNode? n = c.Payload;
            foreach (var p in Parts) { if (n is JsonObject o && o.TryGetPropertyValue(p, out var x)) n = x; else return null; }
            if (n is not JsonValue v) return n;
            // JsonNode.Parse で作った値は JsonElement を内包するため、種類を見てから明示的に変換する。
            // (各分岐を object にしないと、JsonNode への暗黙変換があるため式全体が JsonNode 型に推論されてしまう)
            return v.GetValueKind() switch
            {
                System.Text.Json.JsonValueKind.Number => (object?)Num(v),
                System.Text.Json.JsonValueKind.True => true,
                System.Text.Json.JsonValueKind.False => false,
                System.Text.Json.JsonValueKind.String => (string?)v,
                System.Text.Json.JsonValueKind.Null => null,
                _ => n,
            };
        }
    }
    /// <summary>数値の JsonValue を double に(内部表現が JsonElement / int / long / double のいずれでも)。</summary>
    private static double? Num(JsonValue v)
    {
        if (v.TryGetValue<double>(out var d)) return d;
        if (v.TryGetValue<int>(out var i)) return i;
        if (v.TryGetValue<long>(out var l)) return l;
        if (v.TryGetValue<float>(out var f)) return f;
        if (v.TryGetValue<decimal>(out var m)) return (double)m;
        if (v.TryGetValue<System.Text.Json.JsonElement>(out var e) && e.ValueKind == System.Text.Json.JsonValueKind.Number) return e.GetDouble();
        return null;
    }

    private sealed record Un(string Op, Expr A) : Expr
    {
        public override object? Eval(Ctx c) => Op == "NOT" ? !Truthy(A.Eval(c)) : A.Eval(c) is double d ? -d : null;
    }
    private sealed record Bin(string Op, Expr A, Expr B) : Expr
    {
        public override object? Eval(Ctx c)
        {
            if (Op == "AND") return Truthy(A.Eval(c)) && Truthy(B.Eval(c));
            if (Op == "OR") return Truthy(A.Eval(c)) || Truthy(B.Eval(c));
            var a = A.Eval(c); var b = B.Eval(c);
            if (a is null || b is null) return Op is "=" or "<>" ? (Op == "=" ? Equals(a, b) : !Equals(a, b)) : null;
            if (a is double x && b is double y)
                return Op switch
                {
                    "+" => x + y, "-" => x - y, "*" => x * y, "/" => y == 0 ? null : x / y,
                    "=" => x == y, "<>" => x != y, "<" => x < y, ">" => x > y, "<=" => x <= y, ">=" => x >= y, _ => null,
                };
            if (a is string s && b is string t)
                return Op switch { "=" => s == t, "<>" => s != t, "+" => s + t, _ => (object?)null };
            return Op switch { "=" => Equals(a, b), "<>" => !Equals(a, b), _ => null };
        }
    }
    private sealed record Fn(string Name, Expr[] Args) : Expr
    {
        public override object? Eval(Ctx c)
        {
            switch (Name)
            {
                case "TOPIC":
                    var parts = c.Topic.Split('/');
                    if (Args.Length == 0) return c.Topic;
                    var i = (int)(Args[0].Eval(c) as double? ?? 0);
                    return i >= 1 && i <= parts.Length ? parts[i - 1] : null;  // topic(n) は 1 始まり
                case "TIMESTAMP": return (double)c.Ts;
                case "CLIENTID": return c.ClientId;
                case "ABS": return Args[0].Eval(c) is double d ? Math.Abs(d) : null;
                case "ROUND": return Args[0].Eval(c) is double r ? Math.Round(r) : null;
                default: throw new FormatException($"未対応の関数: {Name}()");
            }
        }
    }

    private static class Lexer
    {
        public static List<string> Lex(string s)
        {
            var t = new List<string>(); int i = 0;
            while (i < s.Length)
            {
                char ch = s[i];
                if (char.IsWhiteSpace(ch)) { i++; continue; }
                if (ch == '\'')
                {
                    int j = s.IndexOf('\'', i + 1);
                    if (j < 0) throw new FormatException("文字列リテラルが閉じていません");
                    t.Add(s[i..(j + 1)]); i = j + 1; continue;
                }
                if (char.IsDigit(ch) || (ch == '.' && i + 1 < s.Length && char.IsDigit(s[i + 1])))
                {
                    int j = i; while (j < s.Length && (char.IsDigit(s[j]) || s[j] == '.')) j++;
                    t.Add(s[i..j]); i = j; continue;
                }
                if (char.IsLetter(ch) || ch == '_')
                {
                    int j = i; while (j < s.Length && (char.IsLetterOrDigit(s[j]) || s[j] is '_' or '.')) j++;
                    t.Add(s[i..j]); i = j; continue;
                }
                if (i + 1 < s.Length && (s.Substring(i, 2) is "<=" or ">=" or "<>" or "!=")) { t.Add(s.Substring(i, 2) == "!=" ? "<>" : s.Substring(i, 2)); i += 2; continue; }
                if ("=<>()+-*/,".Contains(ch)) { t.Add(ch.ToString()); i++; continue; }
                throw new FormatException($"解釈できない文字: '{ch}'");
            }
            return t;
        }
    }

    private sealed class Parser(List<string> toks)
    {
        private int _i;
        private string? Peek => _i < toks.Count ? toks[_i] : null;
        private static bool Kw(string? a, string b) => a is not null && a.Equals(b, StringComparison.OrdinalIgnoreCase);
        public bool Accept(string s) { if (Kw(Peek, s)) { _i++; return true; } return false; }
        public void Expect(string s) { if (!Accept(s)) throw new FormatException($"'{s}' が必要です(位置 {_i + 1}: {Peek ?? "終端"})"); }
        public void End() { if (_i < toks.Count) throw new FormatException($"余分な語句: {Peek}"); }
        public string Ident() { var t = Peek ?? throw new FormatException("名前が必要です"); _i++; return t; }
        public string StringLit()
        {
            var t = Peek;
            if (t is null || !t.StartsWith('\'')) throw new FormatException("FROM の後には 'トピックフィルター' が必要です");
            _i++; return t[1..^1];
        }
        public Expr ParseExpr() => Or();
        private Expr Or() { var a = And(); while (Accept("OR")) a = new Bin("OR", a, And()); return a; }
        private Expr And() { var a = Not(); while (Accept("AND")) a = new Bin("AND", a, Not()); return a; }
        private Expr Not() => Accept("NOT") ? new Un("NOT", Not()) : Cmp();
        private Expr Cmp()
        {
            var a = Add();
            foreach (var op in new[] { "<=", ">=", "<>", "=", "<", ">" })
                if (Peek == op) { _i++; return new Bin(op, a, Add()); }
            return a;
        }
        private Expr Add() { var a = Mul(); while (Peek is "+" or "-") { var op = toks[_i++]; a = new Bin(op, a, Mul()); } return a; }
        private Expr Mul() { var a = Unary(); while (Peek is "*" or "/") { var op = toks[_i++]; a = new Bin(op, a, Unary()); } return a; }
        private Expr Unary()
        {
            if (Peek != "-") return Atom();
            _i++;
            return new Un("-", Unary());
        }
        private Expr Atom()
        {
            var t = Peek ?? throw new FormatException("式が途中で終わっています");
            if (t == "(") { _i++; var e = ParseExpr(); Expect(")"); return e; }
            _i++;
            if (t.StartsWith('\'')) return new Lit(t[1..^1]);
            if (char.IsDigit(t[0]) || t[0] == '.') return new Lit(double.Parse(t, CultureInfo.InvariantCulture));
            if (Kw(t, "true")) return new Lit(true);
            if (Kw(t, "false")) return new Lit(false);
            if (Peek == "(")
            {
                _i++;
                var args = new List<Expr>();
                if (Peek != ")") do args.Add(ParseExpr()); while (Accept(","));
                Expect(")");
                return new Fn(t.ToUpperInvariant(), [.. args]);
            }
            return new Path(t.Split('.'));
        }
    }
}
