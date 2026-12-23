// =============================================================================
// man_cov_pkg : bo dem bin don gian thay covergroup khi trinh mo phong khong co
// license covergroup (Questa Starter, +define+NO_SVVERIF)
// =============================================================================
package man_cov_pkg;
    class man_cp;
        string name;
        int unsigned hits[];
        function new(string n, int nb); name = n; hits = new[nb]; endfunction
        function void sample(int b); if (b >= 0 && b < hits.size()) hits[b]++; endfunction
        function real pct();
            int c = 0;
            foreach (hits[i]) if (hits[i] > 0) c++;
            return 100.0 * c / hits.size();
        endfunction
    endclass
endpackage
