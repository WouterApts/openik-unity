using System.Runtime.CompilerServices;

// The editor tooling and tests share the internal pole section resolver.
[assembly: InternalsVisibleTo("OpenIK.Editor")]
[assembly: InternalsVisibleTo("OpenIK.Editor.Tests")]
[assembly: InternalsVisibleTo("OpenIK.Editor.Timeline")]
[assembly: InternalsVisibleTo("OpenIK.Editor.Timeline.Tests")]
