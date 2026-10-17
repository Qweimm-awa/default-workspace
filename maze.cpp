#include<iostream>
using namespace std;

const int MAXN = 1005;
int n;
char a[MAXN][MAXN];
bool vis[MAXN][MAXN];
int px[MAXN * MAXN], py[MAXN * MAXN], top;

int dx[4] = {0, 1, 0, -1};
int dy[4] = {1, 0, -1, 0};

bool dfs(int x, int y)
{
    vis[x][y] = true;
    px[top] = x;
    py[top] = y;
    top++;

    if (x == n - 1 && y == n - 1) return true;

    for (int k = 0; k < 4; k++)
    {
        int nx = x + dx[k], ny = y + dy[k];
        if (nx < 0 || nx >= n || ny < 0 || ny >= n) continue;
        if (vis[nx][ny] || a[nx][ny] == '1') continue;
        if (dfs(nx, ny)) return true;
    }

    top--;
    return false;
}

int main()
{
    cin >> n;

    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            cin >> a[i][j];

    if (a[0][0] == '1' || a[n - 1][n - 1] == '1' || !dfs(0, 0))
    {
        cout << -1;
        return 0;
    }

    for (int i = 0; i < top; i++)
    {
        if (i) cout << "->";
        cout << "(" << px[i] + 1 << "," << py[i] + 1 << ")";
    }

    return 0;
}
